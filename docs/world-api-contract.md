# World API contract

Physics Engine has one world: `physics_engine::approximate::World`, with `f32` physical state
([technical decisions](technical-decisions.md) D3). The translational integer `World` and
`RotatingWorld3d` were removed without shims; consumers that still use them stay on their old git
pin until they move to Rapier.

The API is designed around how the consuming games use Rapier (D2). It is not a Rapier clone: a
consumer uses a thin adapter, and every capability listed as at parity is checked against Rapier by
the oracle harness (D4). The per-capability parity status is tracked in
[consumer capabilities](consumer-capabilities.md).

## Units and meanings

- `Config::length_unit` declares scene units per metre (1 by default, 100 for a centimetre
  game). Built-in length defaults are defined in metres and scaled by it —
  `World::character_settings()` returns the character defaults (2.5 mm offset, 5 cm snap) in
  scene units; values the game passes explicitly stay in scene units. Query and controller
  tolerances are relative (to magnitudes or to the character offset), so a scene scaled by the
  unit moves identically. The rigid-body dynamics settings are in metres and scaled by it once
  in `World::new`, with Rapier's defaults: `gravity` (0, −9.81, 0) m/s², `contact_slop`
  0.005 m, `sleep_speed` 0.05 m/s for `sleep_seconds` 0.5 s; the restitution threshold is
  1 m/s. `World::config()` returns the configuration as given, in metres.

- Positions and collider dimensions are scene distance units; box dimensions are **half extents**.
- `step(dt)` takes seconds (finite, `0..=0.1`). Elapsed time is kept in `f64`.
- `gravity` is acceleration in distance units per second squared.
- `Body::mass` scales response and force/impulse integration.
- `Body::linear_damping` and `Body::angular_damping` (finite, nonnegative, default 0) are per
  second: after forces, each substep scales the velocity by `1 / (1 + h · damping)`, as Rapier
  does.
- `Body::friction` (default 0.5) and `Body::restitution` (default 0) combine per contact by
  `Body::friction_combine` and `Body::restitution_combine` (`CombineRule::{Average, Min,
  Multiply, Max}`, default `Average`; when the rules differ the later wins), as Rapier's
  defaults and `CoefficientCombineRule` do. `Body::set_material(Material)` sets all four. See
  [contact materials](contact-materials.md).
- `add_force(id, F)` accumulates force for the next step (`F / mass` per substep) and is cleared
  after a successful step.
- `apply_impulse(id, J, point)` changes linear velocity by `J / mass` before the first substep;
  the off-centre component adds angular impulse through the lever arm.

## Body ids and keys

- `add_body(body)` returns the body's `BodyId`: a 32-bit slot and a 32-bit generation packed in a
  `u64`. Slots are pooled (the lowest free slot is reused) and every reuse bumps the generation,
  so the id of a removed body is rejected (`MissingBody`) and never aliases a newer body. Lookup
  is a direct slot index. `BodyId::{slot, generation, to_bits, from_bits}` serve adapters.
- `Body::keyed(key, ..)` (or `body.key = Some(key)`) attaches the game's stable entity id.
  Keys are unique among live bodies (`DuplicateKey`); `World::body_id(key)` finds the live body.
- Ids are handles, not an order (`BodyId` has no `Ord`). Engine ids are never meant to be saved:
  games rebuild physics from game state on load.

## Ordering and determinism

- Every traversal, pair orientation and tie (equal time of impact or distance) follows body
  order: keyed bodies first, by key, then keyless bodies by creation serial within the run.
  Results therefore depend on keys and the current contents, not on slot reuse or the insertion
  order of keyed bodies; a world rebuilt from game state answers queries and character moves
  exactly as the uninterrupted one. Give a body a key when its ties must survive save/load;
  keyless bodies (projectiles and other transient objects) are deterministic within a run only.
  Persistent contact warm-start state is not part of a rebuild; use checkpoints to continue
  dynamics bit-exactly.
- Results are identical across worker counts on the same build and target. There is no general
  cross-target bit-identity claim; the engine's own transcendental functions are portable and a
  pinned fixture hash matches natively and on WASM ([numerics](numerics.md#portable-float-math-576)).
- `World::bodies()` yields the live bodies in body order; `body_count()` counts them.

## Body storage

`Config::body_storage` picks how a world stores its bodies. It is fixed when the world is
created. Both modes give identical results for the same calls: bodies, ids, step reports, query
results and character moves. CI runs every test suite in both modes, and the Rapier oracle
checks that both produce the same traces. Only the cost of adding and removing bodies differs.

| | `Ordered` (default) | `Indexed` |
| --- | --- | --- |
| Layout | one array in body order | arena in insertion order, plus an order index |
| Add after every body | amortized O(1) | O(log n) |
| Add in the middle of the order | O(n) (later records move) | O(log n) |
| Remove any body | amortized O(1) | O(log n) |
| Next step after adds and removes | O(1) after removing the last records of storage (#523), O(n) compaction otherwise | O(1) likewise; O(n + k log k) sort of the k out-of-order adds, O(n) compaction if bodies left a gap |
| Steps, queries, characters | contiguous, in body order | the same (the step sorts the arena first) |

A removal leaves a tombstone. The next step compacts the tombstones away, or a removal does it
once tombstones are half the records. Removing the last records of storage, as transient keyless
bodies are (they sort after every other body), truncates them instead: no body moves, and
appending and truncating keep every position-indexed cache current, so an add/step/remove tick of
such bodies costs nothing per static body (#523). `remove_bodies(&[BodyId])` removes a batch at
once, atomically (a missing or repeated id changes nothing), with one contact-cache and one joint
pass and one island traversal: the surviving world and the contact events are those of removing
them one by one in body order, and the batch does not wake its own bodies, so the returned records
keep their sleeping state. The records come back in the caller's order. Removing a body that touches others also costs
O(contact pairs), because its contacts wake their islands. `set_velocity`, `apply_impulse` and
`add_force` sort `Indexed` storage first when bodies were added out of order, because waking an
island searches storage by body order.

When to pick which:

- **`Ordered`** suits games whose keys mostly grow, such as entity ids handed out in sequence,
  and games that add and remove only a few bodies per tick. Appends and removals are O(1), and
  no index is kept.
- **`Indexed`** suits games that insert many bodies in the middle of the key order between
  steps, such as streaming level chunks with pre-assigned keys or spawning many keyed bodies
  while keyless ones exist (keyless bodies sort after every keyed one). Each add costs O(log n)
  instead of moving the later records.

## Queries

- `overlap_shape` and `cast_shape` query current authoritative poses through the shared
  `rust-kernels` primitives and return stable ids, ordered contact witnesses, outward target
  normals and support velocity; see [floating shape queries](floating-shape-queries.md).
  Translation-only casts hold orientations and target positions fixed.
- `cast_ray` queries a finite segment against current poses with local feature identity; see
  [floating ray queries](floating-ray-queries.md). `cast_ray_first` returns only the earliest
  hit (ties by lower BodyId), the same hit as `cast_ray(..)[0]`, without collecting the rest.
- Queries traverse AABB trees (`bvh-kernels`) kept current by `add_body`, `remove_body` and
  `step`: an incremental tree of moving bodies, and for fixed bodies a four-wide `WideBvh` built
  once by its first use, the first ray or shape query or the first step with an awake body
  (#415, #528); adding fixed bodies only records their bounds. A fixed body added after that
  build waits in the moving tree and joins a rebuild only once it has stayed for two step ends,
  so fixed bodies added for one step and removed after it (a transient lane's resting pieces,
  #523) never rebuild the wide tree. The trees change which bodies are tested, never a result.
- `has_support` checks the active contacts, then looks up the body on both sides of the
  parked contact index. Unrelated sleeping contacts add no pair visits.

## Terrain

`PreparedHeightfield::new(&desc)` with `World::add_prepared_heightfield(&prepared, material, key)`
prepares one terrain once for several worlds (whatever their configuration), as prepared hulls
and meshes do, with results identical to `add_heightfield`; admissions share the prepared grid.
`HeightfieldPreparation::new(&desc)` with `advance(cells)` and `finish()` prepares the same terrain
some cells per call, for a caller that may not stop for the whole grid.
Removing a heightfield body releases the world's reference to its prepared terrain, as removing a
mesh chunk or hull does, so streaming terrain chunks in and out keeps the heap bounded (#614); its
`TerrainId` slot stays for checkpoints.

`add_heightfield(HeightfieldDesc { origin, cell_size, columns, rows, heights, removed_cells, material }, key)`
adds static heightfield terrain (heights row-major, Z rows then X columns, added to `origin.1`;
`removed_cells`, row-major per cell, cuts holes that rays, queries and characters pass through,
like parry's `CELL_REMOVED`) and returns its body, whose shape is `Shape::Heightfield`. Each cell is split along the same
diagonal as parry/Rapier heightfields. Character sweeps recast nearly tangential terrain hits with a small normal nudge so an earlier flat triangle cannot hide the next blocking face. Rays, sphere and capsule overlaps and casts, and
character moves work against it. Box and wedge overlaps (door probes) are tested against the
triangles by the separating-axis test: whether they overlap is exact, and the reported depth and
normal come from the deepest triangle alone. The terrain is a surface, so a box wholly beneath
it does not touch it. Box and wedge casts against terrain return an error. Dynamic boxes take
rigid contacts with terrain automatically, one manifold per triangle under the box as in
Rapier: the triangle's upward normal is the contact normal, the box face most opposed to it is
clipped to the triangle's prism (so ridges and peaks under a face give points), and up to four
points within the contact slop plus the step's approach are kept, ranked by their separation
after the body's current motion. Dynamic spheres take one-point rigid contacts with terrain
(#519): the deepest triangle under the sphere's footprint, with the same diagonals and removed
cells as queries. A non-CCD sphere admits it within the contact slop plus the step's approach,
speculatively, as boxes do; a CCD sphere takes the current contact within the slop, else its
first contact along the substep's translation (the terrain capsule sweep), so it responds at its
swept time of impact and never tunnels. Only the cells under that footprint are visited (the
`sphere-static-contact` work family). Other dynamic shapes take no terrain contacts. Checkpoints record
a fingerprint of each heightfield's description; `Checkpoint::restore` takes the descriptions
again (#452). `add_body` rejects
heightfield shapes.

## Character reconstruction

`move_characters` derives static penetration from the current physical pose. Only an exact
pose proved clear by an overlap query can skip that query before the next physics step;
placement and exclusion changes invalidate the proof. The older clear hint alone cannot
suppress the check: reconstructing a character from its pose/settings applies the same push-out as uninterrupted movement (#500). The hint may
still skip redundant character/character separation; it is not static collision authority.
`Embedded::Stay` continues to leave static penetration in place, while `PushOut` continues
to report the repair separately in `depenetration`. The `character-rebuild` Rapier oracle
checks exact same-backend reconstruction at each tick on the reported terrain patch.

## Authored convex rocks (#180)

`World::add_convex_hull(ConvexHullDesc { vertices, position, material }, key)` admits one
immutable, nondegenerate **static** convex hull from its authored local vertices. The input can
contain duplicates/interior vertices; the reusable `geometry-kernels::hull` QuickHull prepares a
canonical outward-face representation once. The returned body has
`Shape::ConvexHull { hull, half_extents }`: extents conservatively enclose every vertex even if
the local proxy is asymmetric. The game owns the asset-to-scene fit and units (the Greyhaven rock
proxies are fitted and quarter-turned by MMORPG). The engine owns contact queries, broad-phase
admission and stable body/face identities. `add_body` cannot forge a hull id; remove and re-add
releases/rebuilds the prepared geometry. No dynamic hull mass/inertia or hull×hull solver is added.

`PreparedConvexHull::new(&vertices)` runs the QuickHull preparation once; admit the handle into any
number of worlds with `World::add_prepared_convex_hull(&prepared, position, material, key)` (#528).
Results are identical to `add_convex_hull`, which is the same preparation plus admission. Worlds
share the immutable prepared bytes through `Arc`s and each keeps its own derived query cache, so
sharing adds no mutable cross-world state. A checkpoint still stores vertices and rebuilds its own
preparation on restore, unshared.

In this first consumer slice, rays hit the **real convex faces** (with
`RayFeature::ConvexHullFace`), and spheres/oriented capsules have overlap and translation-only
shape casts. Sweeps first clip against a conservative capsule-expanded face envelope; exact
face-interior impacts avoid iterative distance search, while edges, corners, and initial overlaps
use the reusable f64 support-map distance/GJK/EPA kernels. Character movement, grounded
state and line-of-sight queries use those paths. A swept or overlap query with an unsupported
shape returns an explicit query error. Oriented boxes support read-only overlap against
fixed hulls through the shared SAT/clipped-manifold kernel, including exact touching,
containment and empty hull-AABB corners; box translation casts remain unsupported.
Each immutable hull retains one last-used box query frame, keyed by extents and orientation.
Translation reuses its projections; a new frame replaces the old one. A mutex serializes only
this derived query cache, which cloned worlds share with immutable geometry. Witnesses are
recomputed from the current query and target positions. The cache is not checkpoint state;
restore rebuilds it lazily, and `convex_hull_stats` includes its retained allocation. Non-CCD dynamic boxes now receive
rigid contacts against fixed hulls through the shared box/hull SAT and clipped manifolds.
The existing solver admits speculative points using the substep's linear, gravity/force-drift
and angular approach bounds, regenerating the geometry at each substep. Dynamic spheres
take one-point rigid contacts with fixed hulls (#519): the hull face plane of greatest signed
distance gives the contact when the centre is inside the hull or projects onto that face;
edges and corners use the checked segment-distance/GJK/EPA path of sphere queries. A non-CCD
sphere admits it within the slop plus the step's approach, speculatively; a CCD sphere takes
its swept time of impact by the hull's face clip and conservative advancement, as sphere casts
do, and its remaining-time CCD search sweeps hulls the same way. Capsules, hull/hull pairs and
CCD-enabled boxes remain unsupported: an admitted physical
pair returns `CollisionSearchFailed { reason: InvalidGeometryInput, .. }` and rolls back
the entire step. The `boulder-slope` Rapier oracle rolls a 0.5 m debris-material ball down
heightfield terrain into the actual Greyhaven proxy through MMORPG's retained response lane. This does not expose a general box/hull shape sweep or rotational CCD.
MMORPG production no longer has a Rapier fallback (mmorpg#648); its exact hull/mesh geometry runs in retained isolated Engine response worlds. Actual MMORPG
projectiles sweep rays and reflect/stick at their first hit; those query paths use real hull
faces. `QueryHit::feature` and ray hits expose deterministic `ConvexHullFace` identities;
edge/corner witnesses choose the first canonical supporting face plane. Hull poses remain translation-only;
nonidentity body orientations and forged hull query shapes are rejected. The oracle scenario `greyhaven-rock-hulls` uses the first real
Greyhaven asset proxy, without box substitution; run `bash scripts/greyhaven-rock-hulls.sh`
locally (`--perf` for the native release timing gate or `--stats` for exact work counters).

`World::convex_hull_stats(body)` reports canonical vertex/triangle/unique-edge counts and
retained geometry payload bytes (including prepared faces/edges and engine planes, excluding
inline/allocator/world-tree overhead). Immutable geometry is shared across cloned worlds and
reused after moving its fixed body. The `authored-rock-query` complexity family checks local
queries among 16–256 actual Greyhaven rocks, with no full scan or query-time preparation.
The `authored-rock-rigid-contact` family separately checks constant exact SAT/projection work
for one contacting box amid 16–256 distant hulls and no repeated vertex projections on a
warm, unchanged orientation/extent plan; it does not claim constant whole-step work.
Hull/box geometry uses the existing geometry-cache lifecycle: a frame owns immutable hull
geometry and is keyed by body identity, shape and orientation. The two most recent exact
position/margin queries may reuse their positive or negative manifold. Translation with a
new query signature recomputes witnesses, and shape/orientation changes rebuild projections.
Hull faces are prepared first. Queries certified by those faces avoid box-vertex projections
and edge-axis construction; the remaining axes are prepared once on demand and retained.
Removed or unused pair data is pruned; these derived caches are not checkpoint authority.

The opt-in checkpoint format (9 and later) stores canonical hull vertices in their original hull-slot order,
including empty slots for removed hulls. Restore rebuilds the prepared hulls and verifies their
body extents. Ordinary game saves continue to reconstruct collision from game content.

## Halfspaces

`Shape::HalfSpace` is the solid side of the plane through the body position; the outward
normal is the body's local +Y, so the identity orientation gives an infinite floor. It is
static only (mass 0, not external). Every ray and shape query tests it with a closed form,
wherever the query is; a box or wedge meets it at its deepest point. Characters stand,
walk and snap on it. Dynamic boxes, wedges, spheres and capsules rest and slide on it: each
substep tests every halfspace against every awake dynamic body (O(halfspaces · bodies)), keeps
up to four support points within the contact slop plus the substep's approach (the deepest
after the body's current motion, so a tumbling corner about to swing in is kept),
and lets the solver close speculative points exactly to the plane, so fast bodies do not pass
through it. Checkpoints hold halfspaces inline.

## Collision layers

`Body::layers` (`CollisionLayers3d`: memberships and mask) is the one generic filter for solver
contacts, CCD, contact events, position correction and queries: two bodies, or a query's
`QueryFilter::layers` and a body, interact when each one's memberships intersect the other's mask.
That is Rapier's `InteractionGroups::test` with `InteractionTestMode::And`, so a consumer maps its
groups bit for bit. Which bodies share a layer is the game's choice (Q35/Q36); the engine has no
owner, team or faction rule, no pair-exclusion list and no filter callback. Differences from
Rapier, all deliberate: the default is every membership and mask (`CollisionLayers3d::ALL`; Rapier:
membership `GROUP_1`), queries always test their layers (`ALL` by default; Rapier skips the test
without `groups`) and exclude sensors unless `include_sensors` (Rapier includes them unless
`exclude_sensors`), `QueryFilter::exclude` is Rapier's `exclude_rigid_body`, and there are no
separate solver groups. Broad phases are spatial only; layers are read from the body at every
narrow-phase, CCD and query test, so no cache holds a filter decision.

`set_layers(id, layers)` changes them at runtime, as Rapier's `set_collision_groups`: the next
step and query use the new layers. Cached contacts the new layers exclude stop in the next step
(`ContactEvent::Stopped`; the pair's sleeping side wakes, so a crate on an opened trapdoor falls),
sleeping bodies the body now touches under the new layers wake, and characters near it check for
overlap again. Cost: one contact-cache scan (O(cached pairs)) and one query-tree descent. A thrown
weapon that must not hit its thrower leaves on a mask without the characters' layer and gains it
once clear of the thrower (`collision-filters` oracle scenario), without per-player bits; queries
exclude one body with `QueryFilter::exclude`. Character moves filter with `QueryFilter::default()`
and `CharacterMove::exclude`, as the consumers' `move_shape` filters do today.

## Characters

`add_character(id, CharacterSettings)` makes an external (kinematic) upright capsule body a
character. `move_characters(&[CharacterMove], &mut Vec<CharacterMoveResult>)` and its parallel
variant (below) are the only move primitives, over one solver: collide-and-slide that keeps `offset` to every surface it touches, then a grounded
test against walkable static support: like Rapier's ground prediction, support within `offset`
plus 5 cm (in `length_unit`, measured along the ground's normal as Rapier's contact distance)
makes the character grounded without moving it, and a character
that started the move in ground contact (below) and does not move up snaps down to `offset` from
any gap beyond it within `offset + snap_to_ground`, as Rapier's snap. A surface too steep to stand
on that lies in between, such as a step's edge, stops the snap at `offset` from it, also as on
Rapier, and the ground below still counts as support (#650). A step-up needs something to stand on
and never carries the character through a corner it clips; Rapier's does, by up to about a
centimetre at 5 m/s. So no move ends inside static geometry beyond rounding. Crossing a
positive-time grazing triangle support edge preserves height for that move, like Rapier's
edge slide; support is still determined from the final pose, so walking off an edge or
over a hole does not retain grounding. `CharacterMoveResult::ground_contact`
is Rapier's `grounded`: some static contact within that prediction (true distance, in any
direction) faces up at all, a step's rounded edge beside the character included; it is implied
by `grounded` and tested (one overlap query) only off walkable support. This depends on geometry alone, so a world rebuilt from game state
behaves the same. On a walkable slope a move never slips downhill unless its horizontal intent
leads downhill, as Rapier's non-slip slopes: a slide that would point down the slope keeps only
its part along the slope's contour. Another character is no such ground (#309): its
rounded top, however level the contact, is a face too steep to stand on, so a character that
comes down on a head slides off it, and where a wall or a second head beside it leads the slide
back, down along the line the two meet in (below). Rests on heads remain, none of them
grounded. Three are exactly balanced: over the middle of one head, where nothing leans, until the
character steers (where that head's character stands against a wall, not by steering into the
wall or along it with the wall on the right: a character that meets another head-on sidesteps to
its right, here into the wall); in the plane through a head's axis square to a wall beside it, until it steers
along the wall; on the line between two heads, until it steers off that line (steering at one of
the two it may stay). One is stable: a cup of three or more surfaces none of which holds a
character up, with no line of two that leads down out of it. Three cups are measured. The heads
of two characters 0.82 m apart with a wall 0.5 m before their axes, and three or four heads of a
block 0.82 m apart: a character that comes down within 0.4 m of the cup's middle along the wall
(0.2 m in a block) settles into it and stays, whatever it steers for, while the characters below
do not give way (`max_push` `None`). Where they give way and have room to, it pushes them apart
and comes down: beside the wall 95 of 102 such falls were on the ground within 53 ticks, as all
84 in the blocks were within 34; the other 7 stayed up, exactly in the cup's middle, where the
character pushes neither neighbour, or lower between two who had given way a little (open). And
the corner of two walls with one head: a character that comes down in the corner beside one
other on the corner's diagonal (on foot 0.2 to 0.6 m from its axis, a rider of 0.62 m 0.43 to
0.8 m) stays, whatever it steers for, while that character does not give way; beside one wall
alone the same fall is on the ground within 45 ticks. Here a character that gives way does not
free it by itself: only the level share of a move toward another character pushes it, and the
descent down the corner has none. Without steering, or steering into the corner, the character
stays for good and the one below is not moved; steering at that one or along a wall it pushes it
away by no more than it steers with, and comes down when the other is clear of it: after 51 to
890 ticks where a held character steers 0.83 mm a tick, up to 905 where a rider presses into
the corner meanwhile; one on foot that walks into the corner ends under it, which then is
balanced over its head against the walls, as above (open: whether a descent is to push a
character that gives way is undecided). A walker exactly head-on at a wider character's top beside a ledge likewise
stays on the ledge, grounded, until it steers aside; where that character stands 0.3 m farther
from the ledge, its top 0.05 or 0.15 m over it, the walker leaves the ledge and rests between
its edge and the head, not grounded, until it steers aside (`tests/character_hold.rs`). A kinematic or
dynamic body that is no character is still ground to the slide, though the grounded test admits
only static bodies: a character that comes down on its level top rests there and is not grounded
(open). The slide judges a contact with the capsule
inflated by `offset`, the grounded test with the bare capsule, which meets a box's top edge a
little lower and so leaning more: where the level part of the bare contact's normal is between
the limit's sine and `1 + offset / radius` times it (1.9 mm of a 0.32 m capsule's place beyond
the edge at 50°) the non-slip rule rests a character that is not grounded (open, pinned ignored
in `tests/character_hold.rs`; the grounded test stays what a consumer's own bare cast judged by
`World::support_of` finds). A walker that comes down slowly round such an edge beside another
character's head, which is no ground, stops inside that band: off a 1.55 m terrace at 0.4 to
4 m/s, with a rider's top 0.25 m over the terrace 0.05 or 0.2 m aside of its way, in 5 of 6
walks (open, pinned ignored beside the other). A triangle-mesh point or ridge whose faces are all steeper than `max_slope`, such as a
stake's tip, is no walkable support though its contact normal points up (#603): a character on
it is not grounded, does not snap to it and is not held there by the non-slip rule, and the
descent it blocks runs off it (down the touched face, or along the ridge two such points make,
when exactly balanced). Mesh contacts at edges and vertices with a walkable face (ledge and stair
edges, triangulated floors) support as before. Heightfield triangles follow the same rule
(mmorpg#1580): a terrain crease or point whose faces are all just past `max_slope` is no ground,
though its contact normal is within it; primitives are unchanged. This diverges from Rapier,
which perches. `World::walkable_support(&QueryHit, max_slope)` applies the same test to a
consumer's own support cast. A terrain reports one contact per cast, so on the edge where a
steep terrain face meets a walkable one the straight-down support cast can meet the steep face
first though the character stands on the walkable one: the grounded test then takes the walkable
contact of the same terrain within reach (its closest point on a walkable triangle, contact
normal within the limit), at no greater cast fraction than the steep face, so a snap never sinks
into it. `World::support_of(&QueryHit, ShapeCast, max_slope)` gives a consumer's own
straight-down support cast the same answer. Zero desired motion never moves a character;
penetration is resolved first and reported as `depenetration`, apart from `translation`.
`CharacterMove::exclude: Option<BodyId>` names one body the move ignores entirely, as
`QueryFilter::exclude` does for a query (one id comparison per candidate, no group storage):
the slide, depenetration, stepping, snapping and the grounded test all pass through it, as
Rapier's `move_shape` and support cast do through a filter excluding one static collider
(MMORPG opens its floor halfspace over a lake basin). Pushes the character receives exclude it
too, until its next move; a changed exclusion makes the character check for overlap again.
`CharacterSettings::embedded` chooses how a move that starts inside geometry is handled:
`Embedded::PushOut` (the default) pushes the character out as above; `Embedded::Stay` leaves it
in place, as Rapier's `move_shape` does for a moving character: only the requested motion is
resolved, a surface the character is inside blocks only motion into it, and each such contact
steps it 0.1 mm (in `length_unit`) off that surface, as Rapier's normal nudge does. Rapier
0.36.1 depenetrates a character asked for zero motion; `Stay` never moves it then (MMORPG skips
zero-motion moves). Other characters are always separated by the batch (below).
A zero-motion move (desired motion within a thousandth of `offset`) from a pose already verified
clear, which therefore neither slides nor depenetrates, reuses the last such move's `grounded`,
`support` and `ground_contact` exactly while its bitwise pose, `exclude`, the layout generation
and the static geometry it can see are unchanged and that move did not snap (#526): those tests
admit only static bodies, so nothing else can change them. A static body added, removed or given
other layers voids every kept outcome; one moved in place by `set_static_position` voids only
those of the characters within reach of its bounds before or after the move (#633), so a moving
platform costs the characters standing elsewhere nothing. A repeated batch then makes no shape query; after
a step only the overlap check that re-verifies the pose runs. The kept outcome is derived per
character slot, cleared when a character is added or removed, absent after a checkpoint restore,
and not checkpointed.
A move with motion that leaves the character exactly where it stood (a walker pressed against a
wall, a ledge it cannot step or a crowd) keeps its whole result the same way (#635). It slides,
so its outcome also depends on the request and on every body its casts could meet: it is reused
only for the same bitwise displacement and step-up, while the same characters are registered, no
body changed layers, and every non-static body whose bounds meet the bounds of the move's casts
stands in the same bitwise pose (one lookup of the moving-body tree per reuse; at most 16 such
bodies, a move in a denser crowd is not kept). A move that tried to push another character, or
whose casts reached farther beyond the character than it is tall, is not kept. A repeated batch
of blocked walkers then makes no shape query either.
A step-up first asks the body the slide ran into: when the cast forward from the lifted pose
meets that body at least half an offset before its end, the same cast against the world reports
that hit or an earlier one and the step is refused whatever is above, so the casts against the
world are not made (#635). The result is the one those casts give; only a failing cast they would
have made is no longer reported.
`CharacterSettings::plane: Some(height)` makes a planar character: it moves only horizontally
at its height, needs no floor collider and is always grounded with `support` `None`.
Depenetration leaves static and kinematic bodies, not other characters.
`move_characters` runs the moves once each in body order (keyed by key, then keyless by
creation), independent of the order of the slice; each sees the earlier movers at their new positions, and `out[i]` is
the result of `moves[i]`. Characters of a batch that overlap each other are first separated
horizontally, half each (a character overlapping one outside the batch moves the whole way);
that separation is part of `depenetration`. A character blocked head-on by another character
sidesteps to its right instead of locking. `CharacterSettings::max_push: Some(ceiling)` enables
bounded pushing: a mover pushes a blocking character horizontally by at most the smaller of their
two ceilings per move (scene units; `None` on either side: no push) and follows it; the pushed
character keeps its gap to everything else, so walls and other characters stop it, and the part
of the motion it does not yield is handled as above. What a character received from pushes during
the batch is reported as `pushed`, apart from `translation` and `depenetration`. On walkable
surfaces downward intent stops instead of sliding down the slope; horizontal intent follows the
surface. Surfaces steeper than `max_slope` are walls: unless the desired motion rises, the slide
keeps no motion up along them, so a character walking into a too-steep ramp stops at its foot
(Rapier's `max_slope_climb_angle`). Only the horizontal motion's share up the wall is taken
out: a fall pushing into the wall still slides down it by the fall's share, where Rapier drops
the whole motion up the wall and holds the character there until the fall outweighs the push
(mmorpg#1580). Between two static walls whose slides run into each other
(a crease of two too-steep faces) the slide follows the line the two meet in, keeping `offset`
to both and, as on either wall, no motion up along it unless the desired motion rises, so a fall
into a sloping crease slides down it and a level crease holds it (mmorpg#1526). The slides run
into each other when the next cast, which leans off the wall just met, would meet the other
again; between walls more than a right angle apart it does however small the motion's share into
them, so a fall or a jump pressed into a pocket of two upright faces follows their crease whole,
whatever its speed. Where the passes are used up on surfaces that share no such crease (a wall
and another character, two characters, the walls round a nook), what they leave of a descent is
cast once more: along the line the last two surfaces too steep to stand on meet in (another
character is such a surface), which is straight down between upright ones and down beside a head
that lies against a wall; straight down where they meet in no line or the line would lead up. A
level line carries no descent, so a level crease holds a fall as before, and only the motion's
share along it is cast. The cast never descends by more than the move asks for, and a move that
stepped up (below) casts nothing: a step-up leaves its lift as a descent for the next pass, which
sets the character down on the step, and where no pass does (the step-up was the last, or the
passes after it were used up on other surfaces) the character keeps what is left of the lift. Being
used up between surfaces takes two passes, so with `max_slides` 1 nothing is cast and a move ends
at the first surface it meets (`tests/character_hold.rs`). Motion stops `offset` short of whichever touched surface it
reaches first along its normal, not only the first one touched. `CharacterMove::autostep:
Option<Autostep>` is chosen per move, as a consumer chooses Rapier's controller for each call
(ARPG: a walk, when the previous result had `ground_contact` and the player does not take off;
jumps and falls never step). A move with it that runs into a non-walkable static surface, or into another
character, steps up as Rapier's
autostep does: room above for `max_height`, room on top for `min_width`, no too-steep slope there
and no other character to stand on (a step never lands on a head; past a neighbour the move only
grazes it still reaches static ground that rises beyond, which is how a crowd makes its way
over rolling ground);
it is lifted by the step's height and nudged forward by up to `min_width`. A capsule meeting a
step's rounded edge may climb it over several moves, as on Rapier. Snapping to the ground applies
only to moves whose translation did not rise (as Rapier), so a step or a slide up an edge keeps its
height.
`tether_character(id, Tether { anchor, attachment, length, max_pull })` ties a character to a
fixed world point by a rope (#557, a grapple hook; scene units). Each later move, after the
character's depenetration and before its slide, measures the attachment (`attachment` from the
character's centre; characters stay upright) from `anchor` and changes the desired motion so
its part toward the anchor is at least `min(span − length, max_pull)`: a slack rope admits
outward motion up to its slack, a taut one removes the outward part and keeps the part across
the rope (the character swings), and a stretched one draws the character back by at most
`max_pull` per move. The constraint is linearized about the move's start, so motion across a
taut rope stretches it by the arc's second-order excess, which the next move draws back. The
slide, stepping, snapping and grounded test then apply to the changed motion as to any move,
so a pull into a wall or pillar stops at it and a pull up a face slides up it.
`CharacterMoveResult::tether` reports the change, part of `translation`'s request; a consumer
deriving its velocity from `translation` sees it there. `set_tether_length` reels the rope in
or pays it out (the shooter shortens it to the distance reached; the reel's acceleration is the
consumer's), `release_tether` returns and removes it, `tether` reads it. Rejected: a body that is
not a character (`MissingBody`), a non-finite or out-of-range anchor or attachment (1e12), a
length that is not finite and positive, a negative or non-finite `max_pull`, and
`set_tether_length` without a tether (`InvalidInput`). Tethering again replaces the rope; adding
the character again or removing its body releases it. Per move the tether adds constant work to
the tethered character; a world with a tethered character is not checkpointed
(`CheckpointError::UnsupportedTethers`). The `grapple` oracle scenario (C27) checks it against
Rapier's controller with the same rule applied around `move_shape`.
`set_kinematic_position` places an external body without resolving contact; sleeping bodies
within twice the contact slop of its old pose, or touching its new one, wake.
`set_next_kinematic_pose(id, position, orientation)` moves an external body with positive mass
to a pose over the next step, as Rapier's `set_next_kinematic_position(Pose)` on a
`kinematic_position_based` body (#520; solid blades, rotating platforms, swinging doors). The
step gives it the linear velocity and the angular velocity (shorter arc) of that pose change
over its `dt`, so contacts see its real point velocities and push what it strikes; the step ends
with the body exactly at the pose and at rest (velocities zero) until the next target. A later
call before the step replaces the target; `step(0.0)` and a failed step keep it; `remove_body`
drops it. The call places and wakes nothing: the moving body wakes the sleeping bodies it
touches, leaves or meets on the way in the step's contact phase, as any moving kinematic body
does. Its contact pairs are swept with its rotation (conservative advancement: no point of the
pair moves faster than the relative speed plus angular speed × radius, so each round advances by
the proven-free gap; at most 32 rounds, ending early at a proven-safe time), so a fast dynamic or
CCD body is struck within the substep, not passed; its rows are reused across the step's
substeps, advancing by its point velocities, as Rapier's are. Rejected (`InvalidInput`): a
non-external or massless body, a character (moved by `move_characters`), a rotation-locked
body given a new orientation, non-finite or out-of-range positions, an orientation farther than
1e-4 from unit length (it is normalized), and at the step a target whose velocity is out of range
(the step fails before changing anything). Characters touching it behave as on Rapier's
controller: a character walking into its face is pushed out of the overlap (`Embedded::PushOut`;
Rapier moves it by the body's velocity over the coming tick, so it leads by one tick of travel),
and one not moving into it is passed through. Characters are not carried by its rotation. A
pending target is not checkpointed (`CheckpointError::PendingKinematicPose`). The
`rotating-kinematic` oracle scenario covers it.
`set_static_position` moves a static body (mass 0, not external; not a halfspace or heightfield)
in place, as Rapier moves a fixed collider (moving platforms): the layout stays valid, sleeping
bodies it was in contact with or now touches wake, characters it now reaches check for overlap
again, and characters within reach of where it was or is find their support again on their next
zero-motion move (#633). Characters are not carried; the consumer adds a platform's displacement to its riders' moves
(MMORPG's adapter, the `platforms` oracle scenario).
`static_revision() -> u64` changes whenever static geometry a query can see changes: a static body
(mass 0, not external; halfspaces, heightfields, meshes and hulls included) is added or removed
(retirement and a failed step's rollback of one included), moved by `set_static_position`, or its
layers change through `set_layers`. It only increases; dynamic and external (kinematic and
character) bodies, `set_kinematic_position`, `set_next_kinematic_pose` and steps never change it.
A query result that admits only static bodies, from a pose the caller holds, stands while it is
unchanged (MMORPG's `probe_ground_gap` and `grounded()`). Compare revisions of one world only:
`World::new` and a checkpoint restore start at 0.

`move_characters_parallel` takes the same moves and gives the same kind of results, but resolves
every character against the others where they stood when the batch began, so the moves can be
found on several threads. They are then committed in body order. A move is found again, against
the new positions and together with all others left over, when a character committed before it
would come within nine tenths of `offset` of its path (or closer than it already was), or when
its character, or one it pushes, was itself pushed or moved in the meantime. After a few such
rounds the last ones run one after another. So characters never pass through each other or trade
places, overlap only where one was placed on another or pushed out of scenery into it, and then
separate as in a sequential batch. The result is a function of the world and the moves, bit for
bit: the same for any thread count, any order of `moves` (one per character) and any insertion
order of keyed bodies, natively and on WASM (a crowd's hash is pinned on both). The difference
from `move_characters` is only where characters meet: a follower touching the one ahead sees it
where it was, not already gone. The opt-in `parallel` feature finds the moves on the current
rayon thread pool; without it, and with `work-counters`, the same rounds run on the calling
thread. Use one of the two calls consistently where results must match (server and client).

## Persistent projectile CCD

`Body::ccd = true` advances a non-retiring movable body through each admitted swept impact
*within the requested substep*: it resolves an impulse at the earliest time of impact and
re-sweeps the remaining time with the response velocity. Repeated impacts use the existing
`Config::velocity_iterations` budget. On exhaustion, the body remains at its last impact for
the rest of that substep rather than tunnelling (`Report::geometry.ccd_budget_fallbacks`).
`retire_on_impact` bodies instead stop at their impact and leave the world; the game owns their
damage and other attack rules. `Report::swept_contacts` counts admitted remaining-time impulses.
This is **translational** CCD: orientations are held fixed during each sweep, with rotation
integrated between substeps. Sampled rotation is not exact rotational swept collision. The
exception is a pair with a turning kinematic (external) body, which is swept with that body's
rotation by conservative advancement (#520, `set_next_kinematic_pose`).

`ccd-ricochet`, `ccd-glancing`, `ccd-moving-wall` and `ccd-synchronized` (C20, MMORPG #290)
exercise two elastic impacts in one 60 Hz tick, a moving kinematic obstacle, a glancing hit and
eight independent simultaneous impacts. Multiple CCD bodies share a global time-of-impact clock;
unchanged future contacts keep their originally computed TOIs and manifolds, avoiding both repeated
whole-world scans and the loss of equal-time hits after f32 clock rounding. Only changed bodies,
affected cached partners and newly eligible pairs must be re-swept. This does **not** introduce a
general impact-event API: contact transitions remain pair-sorted, not chronological hit metadata.
Rapier 0.36.1's single 60 Hz CCD step stops at its first
impact; the behavioral reference advances the same interval in 64 smaller Rapier steps, while
the ordinary single-step Rapier cost remains a separate blocking performance baseline. Analytic
and independent tests cover full-time continuation, tie order, no tunnelling, budget exhaustion
and checkpoint replay. This proves the engine-side fixture, not adoption in the MMORPG adapter.

The exact narrow-phase already specializes sphere–sphere quadratic TOI, rounded sphere–box
face/edge/corner TOI and box–box swept separating axes. Capsule/wedge cases use the existing
conservative geometry-kernel fallback. A circumsphere proxy for a visual polyhedron is instead
an intentional geometry approximation ([#465](https://github.com/moritzbrantner/physics-engine/issues/465)); it is not equivalent to optimizing an exact shape solver; the `ccd-platonic-proxy` scenario and its [experiment record](consumer-capabilities.md#experiment-circumsphere-proxies-for-dodecahedron-and-icosahedron-visuals-465) use the existing `Shape::Sphere` CCD unchanged.

The independent-sphere 1/8/16/24/32-workload is also a deterministic complexity contract:
all sources hit one wall once or bounce between two walls **twice** within one 60 Hz tick.
With n mutually distant CCD spheres, k=1 or 2 impacts per sphere and b unrelated static boxes,
`pair_tests` and exact shape sweeps are O(k n), independent of b ([#469](https://github.com/moritzbrantner/physics-engine/issues/469);
O(k n²) before). Fixed bodies are pruned through the existing query tree. Moving, kinematic and
sleeping targets go in a transient `bvh-kernels` tree holding each one's conservative padded swept
bound from the last time its trajectory was set to the end of the substep. An impact refreshes
only its participants' leaves, starting from the impact time and never from the pre-impact pose.
It then re-searches only the sources whose leaves overlap a changed body's old or new sweep.
Unbounded targets (half-spaces, non-finite bounds) stay in the unpruned list. A wake rebuilds
the tree, and a changed body outside the tree re-examines every source. Cached events wait in a
versioned min-heap ordered by absolute TOI (`total_cmp`), then by the stable body-order pair key,
then by source. Pair exclusions expire through per-body trajectory epochs instead of a rescan.
Results are bit-identical to the linear scheduler; only candidate counts drop. The moving-body
list still takes one O(n+b) preparation traversal per CCD step, and building the tree costs
O(n log n). There is no absolute wall-clock ratchet.
An explicitly ignored first-tick benchmark repeats 101 constructed worlds per point (setup
excluded) and verifies all admitted hits before reporting the median. With 128 distant statics,
in release builds on Rust 1.99.1 x86_64:

| Simultaneous spheres | Non-CCD, one wall | CCD, one impact (#468 → #469) | CCD, two impacts (#468 → #469) |
| ---: | ---: | ---: | ---: |
| 32 | 60 µs | 311 → 133 µs | 499 → 167 µs |
| 64 | 168 µs | 1,116 → 292 µs | 2,016 → 376 µs |
| 128 | 260 µs | 4,338 → 655 µs | 8,472 → 872 µs |

(Local 4-vCPU Intel Xeon @ 2.10 GHz. #468 measured 6,094/11,251 µs at 128 on a shared Xeon Platinum
8573C.) These cases are deliberately synthetic, not a legal MMORPG bomb rate, and these noisy
wall-clock observations are **advisory**, not CI thresholds. Exact geometric fast paths already
handle the common sphere/box pairs, so adding another sphere solver will not speed up the
scheduler. Dense clusters, where every source really overlaps every other's sweep, are still
quadratic in the true candidate pairs.
To measure full first-step cost without including world setup (advisory on shared hardware):

```sh
cargo test --release --locked --test ccd_scheduler_scaling -- --nocapture
cargo test --release --locked --test ccd_scheduler_scaling -- --ignored --nocapture
cargo run --release --locked -p physics-oracle -- --only ccd-synchronized
bash scripts/collect-work-evidence.sh > /tmp/ccd-work-evidence.json
```

## Contact events

`Report::contact_events` lists the step's contact enter/exit transitions (Q33,
[D7](technical-decisions.md#d7--physical-interactions-reuse-the-world-consumer-gated-q32q38)) as
`ContactEvent::Started(a, b)` and `ContactEvent::Stopped(a, b)`, `a` before `b` in body order.
They are derived from the persistent contact cache, not tracked separately: a pair is in contact
while the cache holds it (the solver found a point within twice the contact slop), and an impulse
on a pair the cache does not hold (a swept or CCD impact, a projectile retired on impact) is a
contact as well.

- Only physical pairs take part: a dynamic body against another dynamic, static, kinematic,
  halfspace or terrain body, when their layers collide. Sensors, query-only shapes and
  `move_characters` produce no events (Rapier's `move_shape` produces none either); sensor
  areas and other logical zones are game-owned and answered by `overlap_shape` with
  `QueryFilter::include_sensors`.
- Per step and pair: at most one `Started` and one `Stopped`, `Started` first. Sustained and
  sleeping contacts report nothing. A pair that touched and separated within the step reports
  both; a contact that broke and re-formed within it reports neither. An uncached impact's
  `Stopped` is held to the next step and dropped if the pair is in contact by then, so a body
  that lands through a swept impulse and rests starts once; a bounce stops one step later.
- Ordered by pair (`a`, then `b`, in body order), so identical across worker counts and storage
  modes, and, for keyed bodies, independent of insertion order.
- `remove_body` and `remove_bodies` stop the removed bodies' contacts; the next successful step reports them, with
  the removed body's id (as Rapier's `Stopped` with `REMOVED`). A body retired on impact reports
  its `Stopped` in the step that retires it. A keyed body re-added with the same key is a new
  pair.
- A failed step reports nothing and keeps the removals and held impacts for the next successful
  step. `step(0.0)` and a quiescent step report what is pending.
- Cost: O(c log c) per step in the c cache insertions and removals; nothing when no contact
  changed. Checked against Rapier's `CollisionEvent`s by the `contact-events` oracle scenario.

`set_kinematic_position`, `set_static_position` and `remove_body` wake the sleeping bodies a
body touched or now touches, so a crate left behind falls and its contact stops in the next step
(#456; placement: one query-tree descent at each pose, no contact-cache scan). Not covered: a
character move does not wake a sleeping body the character leaves, so their contact stays until
that body wakes. Rapier's sensor intersection events,
contact force events and per-collider opt-in (`ActiveEvents`) are not provided; per-step
contact impulses are [opt-in](#contact-impulses). Pending transitions are
not checkpointed: a restored world's events start from its restored cache.

## Contact impulses

With `Config::report_contact_impulses` (off by default; #575, collision damage for
moenarch-games/shooter#75) a successful step fills `Report::contact_impulses` with what each
contact did over the step:
`ContactImpulse { a, b, child_a, child_b, normal, point, normal_impulse }`.

- One entry per pair of touching shapes that took a positive normal impulse: per body pair and,
  for a compound body, per child (`child_a`/`child_b` is the child's index in the authored list,
  `None` for a primitive side). Several manifolds or points of one such contact (a box's
  corners, heightfield triangles) and every substep sum into the one entry.
- `normal_impulse` is in mass × scene length / s: the solver's accumulated normal impulse of
  every contact row in every substep, the end-of-step restitution, and remaining-time CCD
  impacts (a fast bullet's hit, reported in the step it happens). Friction is not included. A
  resting contact reports its share of the weight times the step length, an impact its momentum
  change on top, so a game thresholds the impulse (or impulse over effective mass) per step. As
  Rapier's `ContactPair::total_impulse`, which also sums over the step.
- `normal` is the impulse-weighted unit normal from `a` toward `b` (the impulse pushes `b` along
  it). If the weighted normals cancel, the largest individual contribution supplies the normal
  (first on a tie). `point` is the impulse-weighted world point midway between the surfaces, at the pose each
  row was solved from.
- Ordered as contact events (`a` before `b` in body order, then by `b`), then by `child_a` and
  `child_b`: identical across worker counts and storage modes. A body retired on impact keeps its
  id in the entry of the step that retired it. Sensors, query-only shapes, character moves,
  joints and sleeping pairs contribute nothing. A failed step, `step(0.0)` and a quiescent step
  report none.
- Reporting never changes the simulation. Off, the step records nothing; on, O(r log r) per
  step in the r rows with a positive impulse. The flag is checkpointed (format 14). Checked
  against Rapier by the `collision-damage` oracle scenario (C30).

## Joints

`add_joint(DistanceJoint { a, b, anchor_a, anchor_b, max_length })` ties an anchor on body `a`
to one on body `b` (each in its body's local frame, scene units) by a rope: the anchors are at
most `max_length` apart and may come closer freely, as Rapier 0.36.1's `RopeJoint`
(`DistanceJoint::rope(a, b, max_length)` ties the centres). Rapier's coupled linear limit applies
only its maximum (`FIXME: handle min limit too`), so there is no minimum length here either; a
fixed attachment and rope discretization are later slices (#453), hinges and motors are
[revolute joints](#revolute-joints). Contacts between the joined bodies stay enabled, as
Rapier's default.

- **Ids.** `add_joint` returns a `JointId`, a creation serial never reused within the world
  (`JointId::{to_bits, from_bits}` serve adapters). `joint(id)`, `joint_impulse(id)`,
  `joints()` (canonical order), `joint_count()` and `remove_joint(id)` (`None` for an unknown or
  removed id) read and remove them.
- **Validation.** Both bodies must be live (`MissingBody`) and distinct, at least one dynamic and
  neither `retire_on_impact`; anchors finite and below 1e12, `max_length` finite and positive
  (`InvalidInput` otherwise). Body properties are fixed after `add_body`, so this holds for the
  joint's life.
- **Lifecycle.** `remove_body` removes the body's joints with it, as Rapier's
  `RigidBodySet::remove` does; their ids stop resolving, and a new body in the same slot (a new
  `BodyId` generation) is joined only by joints added for it. Adding or removing a joint, or a
  joint going with its body, wakes the joined dynamic bodies.
- **Order.** Rows run in canonical order: by the pair's body orders (lower first), then by id,
  so keyed worlds solve identically whatever the insertion order, in both storage modes and
  for any worker count.
- **Solver.** Each joint with an awake dynamic side is one frictionless row of the existing
  velocity solve, after the step's contact rows and in the same `velocity_iterations` (and
  convergence or island partitioning): along the rope, with the slack `max_length − distance`
  as its separation. It is rebuilt every substep from the current poses and warm-started from
  its previous impulse like contact history. A slack rope admits closing up to its length
  within the substep (Rapier's `rhs_wo_bias`); a stretched one corrects the excess within the
  substep, at most 3 m/s (in `length_unit`), Rapier's rigid joint softness and
  `max_corrective_velocity`. `joint_impulse` is the last substep's accumulated impulse along
  the rope (tension × substep length); `Report::joint_rows` counts the rows.
- **Islands.** Joined dynamic bodies are one island: they sleep together and a wake reaches
  across the joint. A taut rope holding a body from above supports it for sleep, as a contact
  under it does, so a still hanging load sleeps. A sleeping body joined to a moving external
  (kinematic) body wakes in the next step's contact phase.
- **Driven anchors.** An external body moved by `set_velocity` or `set_next_kinematic_pose`
  drags its rope with its velocity, as Rapier's kinematic bodies. A body moved by
  `set_kinematic_position` or `move_characters` carries no velocity, so a rope follows it only through the 3 m/s
  position correction; a consumer dragging with a character sets the anchor body's velocity.
- **Cost.** O(joints) per substep (rows and the wake test visit every joint, asleep or not);
  nothing without joints. Id lookups take O(log joints) through the live id index and sorted
  records. Removing one joint shifts up to O(joints) records. Body removal visits O(joints) records and drops each
  removed id from the index in O(log joints). `work::Counter::JointRows` counts the visits
  (`step-joints` complexity contract).
- **Failure and checkpoints.** A failed step restores every joint impulse with the rest of the
  transaction. Worlds with joints are not checkpointed: `checkpoint` returns
  `CheckpointError::UnsupportedJoints`.

The `rope-joints` oracle scenario (C21) checks dragged and hanging fixtures against Rapier; see
[consumer capabilities](consumer-capabilities.md).

## Revolute joints

`add_revolute_joint(RevoluteJoint { a, b, anchor_a, anchor_b, axis_a, axis_b, reference_a,
reference_b, limits, motor, contacts })` hinges body `b` to body `a` (#568, for
moenarch-games/shooter#73's wheels, rotors and turrets), as Rapier 0.36.1's `RevoluteJoint`: the
two anchors coincide and the two axes align in the world, leaving one rotational degree of
freedom. Anchors, axes and references are in each body's local frame; for a compound body that
is its body frame at the centre of mass, and `PreparedCompound::{body_point, body_direction}`
convert a mounting point and axis from the authoring frame. `RevoluteJoint::new(a, b, axis)`
hinges about the same local axis on both bodies through their centres, with `.anchors(..)`,
`.axes(..)`, `.limits(min, max)` and `.motor(..)` to refine it. The mounting is authoritative:
a wheel mounted about a different axis drives that way and nothing corrects it.

- **Angle.** The joint angle is the right-handed turn of `reference_b` from `reference_a` about
  `a`'s world axis, in `[-π, π]`; the rate is `b`'s angular velocity relative to `a`'s about
  that axis. `RevoluteJoint::perpendicular(axis)`, the default reference, is the image of +Y under
  the shortest rotation taking +X onto the axis (Rapier's revolute frame), so `new` measures the
  angle as Rapier's `RevoluteJoint::angle` does. `add_revolute_joint` normalizes the axes and
  makes each reference a unit vector perpendicular to its axis.
- **Limits.** `Some([min, max])`, `-π <= min <= max <= π`: one-sided rows that admit closing up
  to a limit within the substep and push a violated limit back. Angles wrap at ±π, so a limit
  range keeps the joint away from the seam; `None` turns freely.
- **Motors.** `Motor::Velocity { rate, max_torque }` drives the joint at `rate` (a rotor or a
  wheel) with at most `max_torque`: under a heavier load it slows or stalls. `Motor::Position
  { angle, max_rate, max_torque }` is a servo: it turns towards `angle` (wrapped, the shorter
  way) at up to `max_rate` and at most `max_torque`, closing the remaining error with a 0.05 s
  time constant so it slows into the target, and holds it. `Motor::Off` is a free hinge. Motors
  are stiff but not rigid: each gives up 1% of the rate change its impulse would make on its
  own, so several motors driving one body through sticking contacts (a robot's wheels) share
  the load instead of locking in an arbitrary split (under a steady load the rate falls a
  fraction of a percent short; a servo holds its angle within about 1e-3 rad). Torques are N·m (mass · scene units² / s²). The game
  sets the command with `set_revolute_motor(id, motor)` every tick; a changed command wakes the
  joined bodies. `set_revolute_limits` changes the limits.
- **Readback.** `revolute_state(id)` returns the angle and rate at the current poses, the motor
  torque averaged over the last step (`motor_torque`, signed like the rate, zero while the bodies
  sleep) and whether the motor was at its `max_torque` in the last substep (`saturated`). A
  stall is `saturated` with a rate far from the command; the game charges energy from the
  torque and the rate.
- **Contacts.** `contacts: false` (the default, Rapier's `contacts_enabled(false)`) drops every
  contact between the two joined bodies in the broad phase and CCD, so a wheel or turret mounted
  against its chassis never touches it; other bodies, including other parts of the same robot,
  still collide.
- **Ids, lifecycle and order.** Revolute joints share `JointId`s with distance joints (one
  serial, never reused). `revolute_joint(id)`, `revolute_joints()` (canonical order: by the
  pair's body orders, then id) and `remove_revolute_joint(id)` read and remove them (`joint`,
  `joint_impulse` and `remove_joint` answer only distance joints). Validation, removal with a
  body and waking are those of [distance joints](#joints). Chains (a body in several joints, as
  a turret's yaw ring between the chassis and the barrel) need nothing more.
- **Solver.** Each substep, every revolute joint with an awake dynamic side becomes one row
  from the current poses: a 3 × 3 block holding the anchors together, a 2 × 2 block aligning the
  axes (half of each position error corrected per substep, at most 3 m/s or 3 rad/s), and
  scalar rows along the axis for the motor (impulse bounded by `max_torque × h`) and each limit.
  While a world has revolute rows, each of the substep's `velocity_iterations` passes solves
  every contact and rope row, then every revolute row (alignment, anchor, motor, limits), so the
  joints have the last word: solved before the contacts, the joints' leftover error fed back as
  a jitter of chassis and turrets on their wheels. Those substeps run their fixed passes over
  the whole world, without the convergence early exit or the island partition. Rows warm-start from the
  previous substep's impulses, and from the previous step's only with `Config::warm_start`.
  `Report::joint_rows` counts revolute rows with the rope rows.
- **Islands and sleep.** Joined bodies are one island and support crosses a joint both ways, so
  a robot resting on its wheels sleeps as a whole once still.
- **Exact continuation.** With `warm_start` off nothing about a revolute joint crosses a step
  boundary but its definition and motor command: a world rebuilt from read-back bodies, the same
  joints and the same commands steps bit-identically (`tests/revolute_joints.rs`).
- **Cost.** O(revolute joints) per substep and per pass; id lookups O(log joints); adding or removing
  one O(joints · log). `work::Counter::JointRows` counts the record visits
  (`step-revolute-joints` complexity contract).
- **Failure and checkpoints.** A failed step restores every revolute impulse, torque and
  saturation with the rest of the transaction. Worlds with revolute joints are not
  checkpointed (`UnsupportedJoints`).

The `revolute-robots` oracle scenario (C29) drives twelve robots with eight joints each against
Rapier; see [consumer capabilities](consumer-capabilities.md).

## Compound bodies

A compound is one dynamic rigid body built from an ordered list of primitive children, each with
its own pose and mass (#567, for moenarch-games/shooter#73's robots), as Rapier's several
colliders with `.mass()` on one rigid body.

- **Preparation.** `PreparedCompound::new(&[CompoundChild { shape, position, orientation, mass }])`
  takes 1 to `MAX_COMPOUND_CHILDREN` (256) boxes, spheres or capsules: valid dimensions, finite
  positions below 1e12, unit orientations (within 1e-4, normalized) and masses in
  `[1e-6, 1e12)` (`InvalidInput` otherwise; wedges, terrain and nested compounds are not
  children). Each child is a uniform solid of its own mass (`Shape::mass_properties`). The total
  mass, the centre of mass and the full inertia tensor follow in f64: each child's tensor turned
  into the authoring frame and moved to the common centre of mass by the parallel-axis theorem,
  then diagonalized (Jacobi). Preparation is deterministic and done once; the same prepared
  compound is admitted into any number of worlds.
- **Body frame.** A compound body's `position` is its centre of mass and its `orientation` the
  principal frame (`PreparedCompound::principal_orientation`, the identity when the authored
  tensor is already diagonal), so the solver keeps one diagonal inverse inertia about the body
  position, as for every other body. `body_pose(origin, orientation)` gives the body pose of an
  authoring origin and `origin_pose(position, orientation)` the inverse; `children()` are in the
  body frame, `authored_children()` as given. `center_of_mass`, `principal_inertia` and `mass`
  read the products. Joint anchors and `apply_impulse` points are in that frame and world
  respectively, as for any body.
- **Admission.** `World::add_compound(&prepared, body)` adds it: `body` supplies the body pose,
  velocities, key, material, layers and flags; its `shape` becomes `Shape::Compound` (bounding
  radius and unit-mass principal moments) and its `mass` the children's total. Compounds are
  dynamic: `external` or `ccd` is `InvalidInput`, as is `add_body` with a compound shape.
  `World::compound(id)` returns the prepared compound, `compound_child_pose(id, child)` a
  child's world pose (for rendering and game hitboxes).
- **Contacts.** A pair with a compound side runs each pair of children (a primitive side is its
  own one child) whose bounds, padded by the pair's reach over the step, can meet, through the
  same narrow phase as primitive bodies, at the child's world pose and its point velocity, in
  child order; the manifolds' arms move to the compound's centre, so the rows act on the whole
  body and the pair keeps one contact-cache entry (warm starting, events, support and sleep as
  for any pair). Halfspaces take each child's contact. Compounds meet primitives, other
  compounds, halfspaces, heightfields and meshes (box and sphere children, as primitives do) and
  hulls (box and sphere children).
- **Sweeps.** Fast pairs take the per-substep translation sweep per child pair as primitive pairs
  do. A `ccd` projectile sweeps a compound target child by child and stops at the earliest.
  Persistent projectile CCD on a compound itself is not supported (`ccd` is rejected).
- **Queries.** `cast_ray`, `cast_ray_first`, `cast_shape` and `overlap_shape` resolve against
  the children and report one hit per compound, its earliest child (ties keep the lower child),
  with `RayHit::child` / `QueryHit::child` set to the child's index in the authored list (`None`
  for every other body). A compound is not a query shape.
- **Rollback.** A body read back from the world keeps its exact pose bits: removing a compound and
  adding it again from its read-back `Body` with the same prepared compound continues exactly as
  any rebuilt body does (the [exact-continuation](#game-owned-sleep-and-exact-continuation)
  contract, `tests/compound_bodies.rs`). The same holds for a world rebuilt from game state.
- **Not yet.** Removing a child at runtime (prepare and re-add the remaining children instead),
  media (`set_medium` is `InvalidInput`), the post-integration position correction (compounds
  are skipped), and checkpoints (`CheckpointError::UnsupportedCompounds`).
- **Cost.** A pair with a compound side poses the children it tests (`work::Counter::
  CompoundChildren`, the `step-compound` complexity contract); queries pose each child of a
  compound they reach. Children are not separate broad-phase leaves: the body's leaf is its
  bounding sphere.

The `compound-robots` oracle scenario (C28) checks mass placement, rolling stability and per-child
hits of twelve robots against Rapier; see [consumer capabilities](consumer-capabilities.md).

## Additional solver iterations

`Body::additional_solver_iterations` (`u8`, `0..=64`, default 0; larger values are
`InvalidInput`) is Rapier's `RigidBodyBuilder::additional_solver_iterations` for one world that
mixes cheap and demanding bodies (#521: MMORPG's upright props at one pass and its tumbling
debris at four, previously two worlds).

- **Islands.** Each substep, the awake dynamic bodies joined by that substep's contact and joint
  rows form islands, as for the contact-island convergence scope; fixed, external and sleeping
  bodies join none, so they never glue two islands together and their own request is unused.
  This is Rapier's grouping (`update_substep_groups`: a union over active contacts and joints
  between awake dynamic bodies, the island taking the largest request among its bodies).
- **Passes.** After the world's `velocity_iterations` passes over every row, each island holding a
  requesting body runs the largest request among its bodies as further passes over its own rows,
  in row order. Islands share no mutable velocity, so an island with extra `e` solves exactly as
  it would with `velocity_iterations + e` passes (fixed passes; with `Config::convergence` its
  extra passes probe for an early exit after 2, 4, 8, ... of them), and every other island's solve
  is unchanged. Rapier spends its extra iterations as extra substeps (a smaller `dt`, with its
  stabilization pass in each); here they are extra velocity passes in the same substep. The
  world's substeps, position correction and the CCD impact budget (`velocity_iterations`) are
  unchanged.
- **Default.** With no live body requesting extra passes the step is bit-identical to a world
  without the field; the solver never looks for islands. Otherwise finding the elevated islands
  is one scan of the substep's rows, and the extra row visits are proportional to the elevated
  islands' rows (`Report::islands.{elevated_islands, extra_iterations,
  extra_constraint_visits}`, `step-additional-iterations` complexity contract).
- **Determinism.** Islands are solved in order of their lowest body, rows in their canonical
  order; the result is the same in both storage modes and for any worker count.

The field is set before `add_body`, like the body's material. The `mixed-iterations` oracle
scenario (C18) runs upright props and extra-pass debris in one world against Rapier.

## Media

`World::set_medium(id, Some(Medium { surface_point, surface_normal, density, flow, linear_drag,
angular_drag }))` puts a dynamic body in a fluid; `None` takes it out (#525). The medium persists
until changed; a change wakes the body's island and the same medium again changes nothing. It is
`InvalidInput` when out of range (surface point and flow components finite and below 1e12 in
magnitude, the normal finite with length in `1e-6..=1e6`, the density finite in `0..1e12`, each
drag finite in `0..1e6`) or set on a body that is not dynamic; `None` succeeds on any body. Only
dynamic spheres, boxes, capsules and rotation-locked wedges exist, so a convex hull never has one.

Each substep the force phase of a body with a medium finds the volume `V_s` below the surface
(`dot(x - surface_point, surface_normal) <= 0`) and its centroid through
`geometry_kernels::primitive3::try_submerged_properties`, then:

- buoyancy `-density * V_s * gravity` joins the forces at the centroid, so it also produces
  torque;
- drag toward the flow is implicit, with `phi = V_s / V`: `v = flow + (v - flow) / (1 + h *
  linear_drag * phi)` and `w = w / (1 + h * angular_drag * phi)`.

A body is held up by its medium for sleeping (`Body::sleep_allowed` applies as usual) when it is
at least partly submerged and the forces on it, summed by magnitude, could not build a tenth of
the sleep speed over the sleep time. A floating body therefore sleeps within a millimetre of its
equilibrium, while one sinking at terminal speed, balanced only in sum, stays awake. Swept bounds
and contact admission add the drift a medium can cause over the step's later substeps. A body
without a medium skips the kernel; each body with one is visited once per substep (`step-medium`
complexity contract) in body order, so results are deterministic and the same in both storage
modes. The `float-brook` and `float-marsh` oracle scenarios (C25) check it against Rapier with
the same force applied through `add_force`.

## Game-owned sleep and exact continuation

`World::set_sleeping(id, bool)` puts a dynamic body to sleep or wakes it, as Rapier's
`RigidBody::sleep()` and `wake_up`, and `World::is_sleeping` reads it. Going to sleep zeroes the
velocities and drops pending forces and impulses; the body then takes no work in a step. Waking
reaches the sleeping bodies touching it, as an impulse does. Wake semantics are unchanged: a
sleeper wakes on disturbing contact from an awake body, `set_velocity`, `apply_impulse`, `add_force`,
and static or kinematic changes around it. Fixed and external bodies are rejected. A game owning
sleep sets `Body::sleep_allowed = false` so the engine's quiet timers stay out of it.

Sleepers cost nothing per step: their contact pairs are parked out of the per-substep walks, so
a step's work follows the awake bodies and pairs only (see the `step` contract, #524).

The `rubble-wake` oracle scenario (C26, #543) checks a pile that settles, is put to sleep and is
woken by a second throw against Rapier's `RigidBody::sleep()`, at MMORPG's lane settings with
[`ContactGeneration::PerStep`](#contact-generation). The exact-continuation guarantee below is
checked by `tests/sleeping_debris.rs` with both contact-generation modes.

**Exact continuation.** With `Config::warm_start = false` and `sleep_allowed = false` on every
awake dynamic body, a world rebuilt from canonical state (keys, poses, velocities and sleep flags;
see `tests/sleeping_debris.rs`) continues bit-identically with the original: the rebuild adds
fixed bodies with the same keys or in the same order first (a fixed body added later wakes what
it touches), then re-adds each dynamic body from its canonical pose in any order and applies
`set_sleeping`. `add_body` keeps an orientation that is already unit to rounding (it normalizes
only otherwise), so a read-back pose keeps its exact bits. Consequences of `warm_start = false` this
relies on:

- no contact history crosses a step boundary for the restitution gate
  ([contact materials](contact-materials.md));
- wake reach (`remove_body`, `set_static_position`, `set_layers` and island traversal) comes from
  current geometry within twice the contact slop rather than from the contact cache; a sleeping
  body whose layers change wakes itself.

The guarantee covers physical state only. Contact events (`Report::contact_events`) and
`World::has_support` stay derived from the retained contact history, so a rebuilt world reports
its contacts as `Started` on its first step and answers no support until a step has run. Joints,
kinematic drive, characters and pending forces are outside it, as is any body the engine put to
sleep itself (`sleep_allowed = true`), whose quiet timers are not canonical state. Worlds with
`warm_start = true` keep their cached traversal and full restitution history.

## Contact generation

`Config::contact_generation` selects when a step regenerates its contacts. It is part of the
configuration: fixed for the world's lifetime and checkpointed.

- `ContactGeneration::Adaptive` (the default) is the general solver. Contacts are generated on a
  step's first substep and their rows reused by later substeps, unless something the reused rows
  cannot represent happens: a sweep or CCD advance, a wake, a sleep or a retirement, a tumbling
  corner of a non-plane pair, or two dynamic bodies that can close within the step (their
  speculative rows would make stacks rock, so the next substep regenerates instead). A pair of
  bodies that can travel more than half the thinner one's smallest half extent within a substep
  takes that substep's swept test.
- `ContactGeneration::PerStep` is the opt-in path for gameplay debris
  ([D8](technical-decisions.md#d8--two-tier-mmorpg-debris-an-opt-in-per-step-contact-path-543)):
  contacts are generated once per step and reused by every later substep, as Rapier does. It
  differs from `Adaptive` only in three simplifications:
  - a tumbling corner does not force a regeneration (the rows advance by their bodies' point
    velocities);
  - a pair of two dynamic bodies that can close within the step is admitted with speculative
    rows instead of being left to the next substep;
  - such a pair that is fast enough to pass through the thinner body within one substep is
    admitted speculatively over the whole rest of the step, the current substep included,
    instead of taking a sweep that covers only the current substep. Each non-swept pair takes
    one geometry query, at the slop plus its reach over the step.

  Everything else is the general solver's: CCD bodies, driven (kinematic) contacts and pairs with
  a fixed body still take swept tests, which regenerate the next substep, as do wakes, sleeps,
  CCD advances and retirements; halfspace contacts, the solver, restitution, sleep and events are
  unchanged. Exact continuation from canonical state holds for both modes.

The `rubble-wake` oracle scenario times and checks `PerStep` against Rapier; every other scenario
runs `Adaptive`.

## Failure behaviour

A returned step error rolls back touched motion, history, sleep and retirement state; time and the
prior successful report are retained ([step transactions](floating-step-transactions.md)). Panics
are excluded. Non-finite inputs are rejected, never saturated.

## Checkpoints

Checkpoints are opt-in (Cargo feature `checkpoints`) for debugging and logging. Versioned physical
checkpoints restore only on their own build and target
([floating checkpoints](floating-checkpoints.md)). Moving between providers or targets
reconstructs physics from consumer-owned game state; Rapier state is never deserialized into a
Physics Engine checkpoint. Worlds with joints are not checkpointed (`UnsupportedJoints`), nor are
worlds holding a `set_next_kinematic_pose` target for the next step (`PendingKinematicPose`) or a
tethered character (`UnsupportedTethers`).
Heightfield heights stay game content: `checkpoint` records a fingerprint of each live
heightfield's description, `Checkpoint::heightfield_bodies()` lists them and
`Checkpoint::restore(&[HeightfieldDesc]) -> Result<World, CheckpointError>` takes their
descriptions in that order, rejecting any other with `TerrainMismatch { index }`. Halfspaces and
character registrations (settings, latest exclusion, known-clear flag) are inline, so a restored
world's characters need no `add_character`; grounded/support state is recomputed by every move
and is not stored (#452).

## Example

`examples/floating_world.rs` is the minimal compiling example; `cargo build --examples --locked`
builds it.


## Resource attribution (#619)

Rigid step reports and opt-in same-thread work counters support attribution by engine call.
Read the [resource attribution guide](resource-attribution.md) for counter scope, retained
capacity samples and the reproducible MMORPG-shaped diagnostic against the Rapier oracle.

## Authored static triangle meshes (#182)

`World::add_triangle_mesh(TriangleMeshDesc { position, vertices, triangles, material }, key)`
admits an immutable fixed chunk. Vertices are local to the authored position; the returned body
is centred on its geometry bounds, as fixed primitives are. Finite, nondegenerate triangles and
valid indices are required; invalid admission is atomic. Surfaces are two-sided, including
arbitrary winding, and open boundaries remain open. A mesh is a set of surfaces, not a filled
bounding box. Triangles retain their input indices across preparation and storage modes.
`PreparedTriangleMesh::new(&vertices, triangles)` with
`World::add_prepared_triangle_mesh(&prepared, position, material, key)` prepares one chunk once
for several worlds, as prepared convex hulls do, with results identical to `add_triangle_mesh`
(#528).

Each chunk retains a local BVH prepared by `rust-kernels`. `triangle_mesh_stats(body)` reports
prepared triangle/node counts and retained geometry bytes (excluding allocator overhead and the
world body tree). Query stats report mesh nodes and triangles actually visited; immutable
preparation is never repeated by a query. World clones share prepared geometry. Moving a fixed
mesh with `set_static_position` changes only its body pose; geometry mutation uses remove and
re-admit. Removing a chunk releases its geometry in that world, invalidates its body ID, and
preserves other chunks' preparations. Cached supported rigid contacts wake their affected bodies.

Supported query shapes are spheres/capsules for overlaps and fixed-orientation translation
casts, plus box/wedge overlaps. Finite rays expose `RayFeature::TriangleMeshTriangle`; shape
queries expose the same input triangle through `QueryHit::feature`. Query normals point toward
the query side, including underside/ceiling contacts. A cast that starts touching or inside a
mesh reports that contact at fraction 0 however long it is, as for any body (#615): a triangle
the motion runs into at once (the most head-on) is reported, otherwise the deepest initial
contact; a later hit never replaces it. Characters use these queries through the
existing movement, grounding, slope and snapping rules; no mesh-specific character solver exists.
Their casts report a mesh's surface the motion runs into, so a starting touch the motion leaves
or follows loses to a later hit, as Rapier's character controller casts without stopping at
penetration: the floor a character slides along cannot hide a wall of the same mesh.

Rigid sphere contacts and translational sphere CCD use the existing response/event scheduler,
including the remaining interval after impact. Non-CCD boxes, including freely rotating debris
and rotation-locked movable props, use two-sided BVH-pruned triangle manifolds with at most
four contact points per triangle and the existing speculative solver. Box CCD and other dynamic
rigid shapes meeting a mesh return
`InvalidGeometryInput` atomically rather than passing through; external capsule characters remain
supported through `move_characters`. Dynamic meshes, rotational mesh/shape CCD and mesh×mesh
response are unsupported. Generic `add_body` cannot forge a mesh geometry slot.

The shared `redbrand-cave` Rapier oracle uses the actual authored PR #640 fixture (centimetres
converted to metres). It checks entrance/floor seams, a lower passage beneath the upper shelf,
the ramp to the shelf, ceiling-limited jumping, grounding, rays and capsule casts on native/WASM.
Character edge nudges accumulate differently between KCC implementations, so this follows the
existing slopes/terrain oracle's physical-clearance and completed-route checks rather than
requiring identical whole trajectories. Single-move mesh probes, static query fractions/normals
and deterministic storage/replay checks remain precise. MMORPG backend selection and in-game
acceptance belong to the consumer repository and are not changed here.
