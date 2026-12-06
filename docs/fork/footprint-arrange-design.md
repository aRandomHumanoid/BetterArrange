# Footprint-aware arrange and cross-object support merging

**Design doc for a strict OrcaSlicer fork**

|  |  |
| --- | --- |
| Status | Draft for review (revision 2.1) |
| Date | 22 October 2026 |
| Revised | 5 December 2026 (see Appendix C) |
| Base | [OrcaSlicer/OrcaSlicer](https://github.com/OrcaSlicer/OrcaSlicer) `main`, after v2.5.3 (28 November 2026); pin to a specific commit before M0 |
| Scope | Fork only, no plugin API |
| Owner | TBD |

Items marked **(V1)**, **(V2)** and so on depend on facts not yet checked against the current Orca source. Section 12.1 lists them, with when each must be resolved and what changes if it turns out false.

---

## 1. Summary

Orca’s auto-arrange places each part using the convex hull of its whole shadow on the bed. It ignores supports and rafts, allows for brims at most as a uniform margin (V2), can’t nest concave parts into each other, and can’t put a short part under a tall part’s overhang. The result is wasted bed space in some cases and G-code path conflicts in others.

This fork replaces that with arrangement driven by sliced geometry. Each object is sliced once, on its own, its real printed footprint (body, supports, brim, raft) is captured per height band, and a new nesting engine places parts so that nothing collides at any height. A second feature merges overlapping supports from different objects into a single printed region per layer, so supports can share space instead of forcing parts apart.

The fork delivers four features:

1. **Sliced footprints.** Arrange uses what will actually be printed, not the mesh outline.
2. **Layer-aware collisions.** Z bands let short parts sit under self-supporting overhangs, with a vertical clearance.
3. **Concave nesting.** A jagua-rs/sparrow-based engine nests parts into each other’s gaps.
4. **Cross-object support merging.** Overlapping support bases print as one region instead of conflicting.

---

## 2. Background

### 2.1 Current behavior

These points reflect the Prusa-lineage code Orca inherits and haven’t yet been checked against current `main` (V2, V4).

- Arrange builds each item from a 2D convex hull of the object’s volumes projected onto the bed (`convex_hull_2d`), then places items with libnest2d’s no-fit-polygon placer.
- libnest2d doesn’t support concave shapes, which is why hulls are used.
- When rotation is enabled, the inherited arrange code tries rotations in 90° steps.
- Supports, rafts and organic-support discs aren’t part of the arrange shape. They’re generated later, during slicing. Brims are, as far as we know, allowed for only as a uniform margin around the hull.
- Orca’s arrange also carries constraints inherited from Bambu Studio that any replacement must keep, including plate grouping by bed temperature and filament compatibility, the extrusion-calibration keep-out, alignment options, wipe tower handling and locked plates.

### 2.2 Why it matters

Parts arranged at default spacing regularly end up with overlapping supports or brims, which Orca reports as G-code path conflicts. This has been reported repeatedly in the PrusaSlicer lineage Orca inherits from (see Appendix B), and the main upstream response so far has been the conflict warning rather than a change to arrange.

Supports can’t simply overlap because each object’s supports are generated and extruded independently. Overlapping support islands within one object are unioned before toolpaths are generated, but the same overlap across two objects is extruded twice.

### 2.3 The key enabler

Profiles are extracted from a private, single-object slice (section 6.1), so they don’t depend on the state of the plate. Once built, a profile is cached and reused across arranges, so arrange can try many layouts against cached geometry.

In the Prusa-lineage pipeline, moving an instance in XY doesn’t invalidate that object’s slices or supports. Only print-level steps (skirt/brim, prime tower, G-code export) re-run. On a plate that’s already sliced, applying an arrangement is therefore cheap.

> **Assumption A1′:** an object’s support and brim geometry don’t depend on its XY position on the bed or on other objects, apart from brim clipping against neighbors, which only removes brim. Consequently, an XY-only move keeps `posSlice` through `posSupportMaterial` valid for every support type. Verify in `Print::apply` and in each support generator early in M0 (V1).

---

## 3. Goals and non-goals

### Goals

| ID | Goal |
| --- | --- |
| G1 | No arrange-induced G-code conflicts on the first layer (supports, brim, raft, organic discs). |
| G2 | Parts may occupy space under other parts’ self-supporting overhangs, with a configurable vertical clearance. |
| G3 | Concave parts nest into each other’s gaps. |
| G4 | Overlapping support bases from different objects merge into one printed region. |
| G5 | Before it’s applied, every arrangement is checked, by code independent of the nester, against footprint profiles that overestimate the printed geometry by construction. |
| G6 | With all new features off, G-code is identical to upstream for the same positions, apart from the version header and the config block (section 9). |
| G7 | Arrange is deterministic: the same build, given the same input, produces the same layout (section 6.4). |

### Non-goals

- Re-orienting parts in 3D during arrange. Orientation stays a printability decision.
- Sequential (“by object”) printing. That mode keeps the existing arrange path.
- Changing how supports are generated, beyond the merge pass.
- A plugin API. This is deliberately a strict fork.
- Supports that route around or land on neighboring parts (plate-level support generation). Listed as future work.
- Identical layouts across platforms (for example x86 and ARM). Floating-point differences make this impractical.

---

## 4. Terminology

| Term | Meaning |
| --- | --- |
| Footprint print | A private `Print` holding one object at a canonical position, used only to extract its profile (section 6.1). |
| Shadow | Union of a part’s printed outline over all heights. Used as a cheap first-pass collision test. |
| Footprint profile | A part’s printed outlines, grouped into Z bands. Stored relative to the object. |
| Band | A height range `[z_lo, z_hi)` whose outline is the union of every layer it covers. |
| Hard outline | Part body and support interface layers. Collides with everything. |
| Soft outline | Support base, raft, and any brim around support bases. Collides with hard outlines and body brims, and with other soft outlines unless merging is allowed for that pair over that height range (section 6.7). |
| Brim outline | The brim around the object’s body, as generated for that object alone. First band only. Collides like a hard outline, except possibly with other brims (section 6.3, V3). Brim around supports counts as soft. |
| Z clearance | Minimum vertical gap between outlines of different parts that overlap in XY (section 6.3). |
| Merge signature | Hash of the settings that must match for two objects’ support bases to merge (section 6.7). |
| Merge pass | A per-layer step that combines overlapping soft regions from different instances into one region. |

Support interface layers count as hard on purpose. They sit directly under a part, so two objects’ interfaces overlapping means the parts themselves are too close.

---

## 5. Architecture overview

```mermaid
flowchart TD
    A["User presses Arrange"] --> B{"Explicit arrange with footprint mode on?"}
    B -- no --> L["Legacy arrange (unchanged)"]
    B -- yes --> C["Footprint prints: slice stale objects on their own"]
    C --> D["FootprintBuilder: build or reuse profiles"]
    D --> E["Nester backend: hulls or concave"]
    E --> R{"Any item rotated, or on a plate with different geometry settings?"}
    R -- yes --> S["Re-slice those items; refresh their profiles"]
    R -- no --> V["Independent band check"]
    S --> V
    V -- "collision on a refreshed item" --> P["Re-place those items, others fixed (at most 3 tries)"]
    P --> V
    V -- "any other collision (bug)" --> X["Log inputs and seed"]
    X -- "backend B failed" --> E
    X -- "backend A failed" --> L
    V -- clean --> G["Apply moves as one undo step"]
    L --> G
    G --> H["Print::apply keeps slices"]
    H --> I["psSupportMerge (if enabled)"]
    I --> T["Brim (one per merged region), prime tower"]
    T --> J["G-code export + ConflictChecker"]
    J -- conflicts --> K["Notification with Re-arrange action"]
    J -- clean --> M["Done"]
```

### Components

New code uses the `Slic3r::footprint` namespace. The Prusa-lineage `Arrange.hpp` already uses `Slic3r::arrangement`, so reusing that name would mix fork and upstream types. Directory names below are provisional until V4 confirms they’re free.

| Component | Location | Status | Responsibility |
| --- | --- | --- | --- |
| `FootprintProfile`, `FootprintBuilder` | `src/libslic3r/FootprintArrange/Footprint.{hpp,cpp}` | New | Run footprint prints, extract and compress profiles, cache by key. |
| `BandedCollision` | `src/libslic3r/FootprintArrange/BandedCollision.{hpp,cpp}` | New | Pairwise collision rules for banded outlines, Z clearance, and the shared `can_merge_soft` predicate. |
| `LayoutValidator` | `src/libslic3r/FootprintArrange/LayoutValidator.{hpp,cpp}` | New | Independent Clipper-based check of a proposed layout. |
| Backend A | Existing arrange core and libnest2d NFP hook | Modified | Profile-derived shapes inside the existing pipeline. |
| `INester`, backend B adapter | `src/libslic3r/FootprintArrange/Nester*.{hpp,cpp}` | New | Interface and C++ side of the concave engine. |
| Rust nesting crate | `src/rust/footprint_nester/` | New | Composite items on a patched jagua-rs, sparrow-style search, effort budget, C ABI. |
| Arrange job | `src/slic3r/GUI/Jobs/ArrangeJob.{hpp,cpp}` | Modified | Footprint prints, profile collection, rotation and plate re-checks, apply, undo snapshot. |
| Support merge | `src/libslic3r/Support/SupportMerge.{hpp,cpp}` | New | Cluster and merge overlapping support bases across instances. |
| Print pipeline | `src/libslic3r/Print.{hpp,cpp}` | Modified | New print step `psSupportMerge`, run before the brim step; shared-region table. |
| Brim | `src/libslic3r/Brim.cpp` | Modified | Generate brim around merged support regions instead of their source islands. |
| G-code | `src/libslic3r/GCode.cpp` | Modified | Emit shared support regions outside object labels; skip suppressed support-base extrusions per instance. |
| Conflict checker | `src/libslic3r/GCode/ConflictChecker.{hpp,cpp}` | Modified | Apply the same suppression; treat shared regions as their own owner. |
| UI | Arrange settings popup, Prepare view | Modified | Toggles, progress stages, footprint overlay. |

---

## 6. Detailed design

### 6.1 Pre-arrange slicing

When footprint mode is on and arrange is triggered explicitly (section 6.9), `ArrangeJob` first makes sure every object involved has a fresh profile. That includes unselected and locked objects that will act as fixed items (section 6.5).

- **Footprint prints.** For each object without a fresh profile, the job builds a private `Print` holding a one-object model: the object with a single instance at a canonical position (bed center), with its rotation, scale and mirror unchanged. It runs the object steps up to `posSupportMaterial`, then calls brim generation directly, with skirt disabled. It extracts the profile and destroys the `Print`. It doesn’t use `Print::process()`, which as far as we know runs every object step (perimeters, infill and so on) before any print-level step such as the brim. Which object steps support generation depends on in Orca is V10; if supports need perimeters, footprint prints cost more. This never touches the plate’s `Print` or `BackgroundSlicingProcess`, so it works when objects are off the plate, across its boundary or overlapping each other, and on any plate.
- **Why not the plate’s `Print`.** Orca doesn’t slice objects that sit across a plate boundary and doesn’t assign off-plate objects to any plate, which is exactly the state in which people press Arrange. Background slicing also handles only one plate at a time.
- **Config.** A footprint print must get exactly the config the object would get on its plate, including per-object overrides and any per-plate settings that affect geometry. Build it with the same code path the plate uses (V5), and include it in the cache key (section 6.2). A mismatch here makes profiles silently wrong; the post-slice conflict check (section 6.8) is the backstop.
- **Execution.** Runs off the UI thread, with up to two footprint prints at once by default. Each `Print` already runs in parallel internally, but small objects don’t keep every core busy. The limit drops to one when available memory is low, and the default is tuned from M0 measurements. The dialog shows per-object progress and a cancel button. Cancelling leaves the layout unchanged and keeps the profiles already built. The dialog also offers “Arrange without footprints”, which runs legacy arrange.
- **Reuse.** Profiles are cached by key across arranges. Instances of one object share a profile, so cost scales with unique objects, not instances. On a plate whose objects all have fresh profiles, arrange starts immediately.
- **Cost.** The first arrange of an object pays for one slice through supports on its own, and the plate’s real slice later repeats that work. Later arranges are cheap. On a fresh plate with many unique objects that use tree or organic supports, the first arrange can take minutes, not seconds; M0 measures this on the fixtures.
- **Background profiles (optional).** With `arrange_background_profiles` on, footprint prints run at low priority while the app is idle, after objects are added or their settings change, so an explicit arrange usually finds profiles ready. Any edit cancels the affected background work. Off by default until M0 measurements show the idle CPU cost is acceptable.
- **Multiple plates.** Profiles are built with the config of the plate the object is on. If the nester moves a part to a plate whose geometry-relevant settings differ, that part is re-sliced for the new plate before the layout is checked, and re-placed if needed, exactly like a rotated part (section 6.4).
- **Fallback.** If a footprint print fails for an object (for example, a non-manifold mesh or an invalid config), that object falls back to its legacy shape and the job shows a warning. Objects larger than the bed are reported as unplaced by the nester.
- **Later optimization (not v1).** Profiles could also be read from a plate `Print` that’s already sliced through supports, relying on A1′. A profile read this way must be identical to one from a footprint print, or determinism (G7) breaks.

### 6.2 Footprint extraction

#### Data model

```cpp
namespace Slic3r::footprint {

struct FootprintBand {
    double      z_lo, z_hi;   // mm, world Z, half-open [z_lo, z_hi):
                              // bottom of the lowest layer to top (print_z) of the highest
    ExPolygons  hard;         // body + support interface
    ExPolygons  soft;         // support base + raft (+ brim around supports, band 0)
    ExPolygons  brim;         // brim around the body; band 0 only
    Polygon     hard_hull;    // convex hulls, for backend A (band 0's hard hull includes the brim)
    Polygon     soft_hull;
};

struct FootprintProfile {
    ObjectID                    object_id;        // runtime only; never used for seeds
    std::vector<FootprintBand>  bands;            // sorted by z_lo; bands[0] is the first layer
    ExPolygons                  shadow;           // union of all outlines (first-pass test)
    BoundingBox                 bbox;
    size_t                      key_hash;         // see "Cache key"
    uint64_t                    content_hash;     // mesh + settings; stable across sessions; seeds the nester
    std::vector<std::pair<coord_t, coord_t>>
                                support_layers;   // scaled [bottom, top) of every support and raft layer, sorted
    uint64_t                    merge_signature;  // section 6.7
    double                      max_layer_height; // mm, for the Z clearance floor
};

} // namespace Slic3r::footprint
```

#### Sources for each layer

All geometry is read in object-local coordinates from the footprint print.

- **Hard:** union of `Layer::lslices` for each object layer, plus the support interface islands at that height.
- **Soft:** union of the support base islands from the matching support layer, including raft layers. Organic-support discs and first-layer support expansion are already part of this geometry.
- **Brim:** the brim produced by the footprint print’s brim generation for this object alone. Auto brim width, brim ears and painted ears are therefore real, not estimated. On the plate, Orca generates brims print-wide and clips them against neighbors; clipping only removes brim, so the brim of an object on its own contains the brim that will print (V3). Brim around the body goes into `brim`. Brim around support bases, if Orca generates one (V3), goes into `soft`, because it has to merge along with the support it surrounds (section 6.7). Telling the two apart may mean generating them separately, from body islands and from support islands (V3).
- **Skirt:** not part of any profile. It’s handled as a margin on the bed (section 6.5).

#### Band compression

The first layer is always its own band, since brims, support bases and rafts all live there. After that, layers are merged greedily:

```text
start band b at layer 1
for each next layer L:
    U = union(b.outline, L.outline)          // hard ∪ soft
    waste = area(U) - min_area(layers in b ∪ {L})
    if waste <= tau * area(U) and b.height < H_max:
        extend b with L
    else:
        close b; start a new band at L
if band count > max_bands: raise tau and recompress
```

Defaults: `tau = 0.10`, `H_max = 20 mm`, `max_bands = 32`. Hard and soft outlines share band boundaries but are stored separately.

> **Invariant (tested):** for every layer `L` in band `b`, `hard(L) ⊆ b.hard` and `soft(L) ⊆ b.soft`, and `b.z_lo`/`b.z_hi` enclose every layer in `b`. Bands can only overestimate a part, never hide a collision. G5 rests on this invariant, so it’s property-tested over a generated corpus of meshes and settings, not only on fixtures (section 9).

#### Spacing

Every outline is grown by half the arrange spacing, so two parts placed edge to edge end up a full spacing apart. The Z clearance is applied in the collision test (section 6.3), not baked into bands.

#### Cache key

A profile is reused only when all of these match:

- Object ID and mesh/volume revision.
- Object transform without XY translation (rotation, scale, mirror, Z offset).
- A hash of the resolved config the footprint print used: layer height, variable layer height profile, support, raft and brim settings, per-object overrides, geometry-relevant per-plate settings, and XY shrinkage compensation.

Instances of the same object share one profile, each with its own XY offset. Instances with different Z rotations get separate profiles.

`content_hash` is computed from mesh data and settings, not runtime IDs, so it’s the same after a project is saved and reopened.

### 6.3 Collision model

Parts A and B, at offsets `tA` and `tB`, collide if a band `a` of A and a band `b` of B are within the Z clearance `c` of each other in height (`a.z_lo < b.z_hi + c` and `b.z_lo < a.z_hi + c`) and any of the following is true:

| Pair | Collides? |
| --- | --- |
| hard vs hard | Always |
| hard vs soft | Always |
| brim vs hard or soft | Always |
| brim vs brim | Always, unless V3 confirms Orca already resolves overlapping brims, in which case never |
| soft vs soft | Unless `can_merge_soft` allows it over the height range where the two bands overlap (section 6.7). Bands that are within `c` but don’t overlap are never mergeable. |

Bands are compared by height range, not layer index, so parts with different layer heights compare correctly.

#### Z clearance

`c = max(arrange_z_clearance, 2 × max(A.max_layer_height, B.max_layer_height))`, with `arrange_z_clearance` defaulting to 1.0 mm. Without a clearance, a short part’s top and an overhang one layer above it would fuse. At about the support top Z distance they bond weakly and mark the surface, and drooping overhang perimeters can sag a few tenths of a millimeter. Fixture 2’s physical print validates the default.

#### Evaluation order

1. **Bounding boxes.** If they don’t overlap, stop.
2. **Shadows.** Test the two shadows. Most candidate positions end here.
3. **Bands.** Walk both band lists with a two-pointer sweep over height ranges extended by `c`, and test outlines per the table above.

#### Independent check before applying

After the nester returns a layout, `LayoutValidator` re-checks every pair whose shadows overlap. It uses the same bands and rules, but separate code: plain Clipper intersections in C++, not backend A’s no-fit polygons or backend B’s Rust collision engine.

- **What it guarantees.** Bands contain every layer (invariant above), so a layout that passes this check doesn’t collide at any layer, up to the brim caveat (V3) and the config caveat in section 6.1.
- **What a failure means.** A bug in a backend, for example a coordinate or orientation error across the C ABI, or a non-conservative polygon simplification. The failure is logged with the seed and inputs, the layout is discarded, and the job falls back: backend B to backend A, and backend A to legacy arrange with a warning that supports weren’t considered. There is deliberately no “add spacing and retry” loop, which would hide bugs.
- **What it doesn’t catch.** It shares profiles and the rule table with the nester, so a wrong profile or a wrong rule passes. Those are covered by the invariant property test, unit tests of the rules, and the post-slice conflict check (section 6.8).
- **What it doesn’t recover.** Coarse bands cause false collisions (wasted space), never missed ones. That waste is controlled by `tau` and `max_bands` and measured in M2.

Items placed at a new rotation, or on a plate with different geometry settings, are re-sliced and re-checked before this point (section 6.4).

### 6.4 Nesting engine

#### Interface

```cpp
namespace Slic3r::footprint {

struct NestItem {
    size_t                   id;
    const FootprintProfile*  profile;
    std::vector<double>      rotations_deg {0.0};  // translation-only by default
    bool                     fixed = false;        // unselected or locked parts
    Vec2d                    fixed_position;
    int                      preferred_plate = -1;
};

struct NestPlate {
    ExPolygon   printable_area;   // bed shape, shrunk for skirt
    ExPolygons  first_layer_keepout;
};

enum class Objective { Center, AlignCorner, AlignY, MinimizePlates };

class SoftMergeTable;  // precomputed can_merge_soft results per band pair (section 6.7)

struct NestRequest {
    std::vector<NestItem>   items;       // one plate group (section 6.5)
    std::vector<NestPlate>  plates;      // plates this group may use
    double                  z_clearance;
    const SoftMergeTable*   soft_merge;
    uint64_t                effort;                   // iteration budget; the only budget that affects the result
    double                  wall_clock_cap_s = 30.0;  // safety cap; hitting it makes the result non-deterministic
    Objective               objective = Objective::Center;
    uint64_t                seed;                     // from content hashes and fixed positions, order-normalized
    std::function<bool()>   cancelled;
};

struct Placement { size_t id; int plate; Vec2d offset; double rotation_deg; };

struct NestResult {
    std::vector<Placement>  placements;
    std::vector<size_t>     unplaced;
    bool                    deterministic;  // false if the wall-clock cap or a cancel cut the search short
};

class INester {
public:
    virtual ~INester() = default;
    virtual NestResult nest(const NestRequest& req,
                            const std::function<void(const NestResult& best)>& on_progress) = 0;
};

} // namespace Slic3r::footprint
```

`can_merge_soft` is evaluated only in C++. The nester receives its results as a per-band-pair table, so the nester and the merge pass can’t disagree about which supports may overlap.

#### Backend A: libnest2d with banded hulls (M1–M2)

Backend A is a change to the existing arrange pipeline, not a new implementation behind `INester`. That way it keeps all of Orca’s existing constraints, placer, objective functions and alignment options (V2).

- **M1.** Merging isn’t available yet, so hard, soft and brim outlines all collide with everything. Each item is therefore a single convex polygon: the hull of the profile’s shadow, first-layer soft outline and brim. libnest2d itself is unchanged. Orca’s existing brim inflation (V2) is disabled for items with a profile, so the brim isn’t counted twice.
- **M2.** Banded no-fit polygons. This needs a hook into libnest2d’s NFP calculation, which is a larger change than M1:

```text
NFP(A, B) = union over band pairs (a, b) within c of each other in height of:
              NFP(hard_hull(a), hard_hull(b))
              NFP(hard_hull(a), soft_hull(b))  and the reverse
              NFP(soft_hull(a), soft_hull(b))  only where the merge table says the pair collides
```

Each term is a Minkowski sum of two convex polygons, which libnest2d already computes. The placer already unions the no-fit polygons of all placed items, so the change stays inside the NFP calculation. Fixed items (unselected parts, the prime tower) enter as already-placed items. Backend A folds the brim into band 0’s hard hull, so it never uses the brim-vs-brim relaxation; that only makes it more conservative than the validator.

Limit: each band is still a convex hull, so this backend can’t nest into concavities.

#### Backend B: jagua-rs/sparrow (M3+)

- **Packaging.** A Rust static library under `src/rust/footprint_nester/`, built through Corrosion (CMake integration for Cargo) and exposed through a small C ABI with a cbindgen-generated header. Polygons cross the boundary as flat arrays of millimeter coordinates.
- **Composite items.** As far as we know, jagua-rs handles one simple polygon per item (V6). The crate extends its collision engine with composite items: an item is a set of simple polygons that move rigidly together, each tagged with a height range and a class (hard, soft or brim). That one mechanism covers bands, outlines with several islands, and polygons with holes, which are split into simple pieces before crossing the C ABI. Collisions between shapes follow section 6.3, with soft-vs-soft decided by the merge table. This patches jagua-rs, so the crate vendors a patched copy, and the extension is offered upstream. This is the largest technical risk, so M3 starts with a spike that validates composite items, including performance with many shapes per item.
- **Fixed bed.** sparrow is built for strip packing, where it repeatedly solves “do these items fit in this container?” and shrinks the container. A plate is already a fixed container, so the fork runs that feasibility search directly against the bed. For a compact layout, it then shrinks a virtual region inside the bed (centered, or anchored to a corner per the alignment setting) until the effort budget runs out.
- **Multiple plates.** Overflowing parts move to the next plate in their plate group, and a new plate is created if needed. Confirm what bin-packing support jagua-rs exposes before designing this in detail (V6).
- **Determinism.** The search budget is an iteration count (`effort`). The number of worker threads is fixed regardless of core count, and worker results are combined at fixed iteration boundaries, with ties broken by worker index. The seed is derived from the sorted content hashes of the items and the positions of fixed items, never from runtime `ObjectID`s, which change when a project is reopened. So the same build given the same input gives the same layout (G7). A wall-clock cap (default 30 s) returns the best layout found so far; a result cut short by the cap or by cancelling is marked non-deterministic in the log. Determinism matters for pressing Arrange twice, CI assertions and bug reports. Undo restores saved positions and doesn’t depend on it.
- **Effort.** The UI offers Low, Medium and High, mapped to iteration budgets calibrated so that Medium finishes in about 3 seconds for 50 parts on a reference machine. Slower machines take longer at the same level. The search keeps the best valid layout so far, shows it as progress, and returns it if cancelled.
- **Rotation.** Translation-only by default. If 90° Z rotations are allowed, the nester uses cached bands rotated geometrically, which is exact for 90° in integer coordinates. The real geometry can still differ, because slicing and grid-aligned support patterns aren’t rotation-invariant. So before the layout is checked, every item placed at a new rotation is re-sliced at that rotation in a footprint print, and its profile is refreshed and cached under that rotation. Collisions involving those items are expected, not bugs: those items are re-placed with everything else fixed, up to three times, after which they’re placed unrotated using their original profiles, or reported unplaced if they don’t fit. The layout is applied only after it passes the independent check.

#### Backend decision

| Option | Concave parts | Speed | Effort | Decision |
| --- | --- | --- | --- | --- |
| A: libnest2d, banded hulls | No | Fast | Low | Default through M2. Remains the fallback when the Rust backend is disabled or fails the check. |
| B: jagua-rs/sparrow | Yes | Seconds, by effort level | High | Target engine from M3. |
| C: Raster grid with FFT collision search | Yes, to grid resolution | Fast | Medium | Fallback if composite items on jagua-rs prove impractical. Rasters handle islands and holes with no extra work. |
| D: Exact integer programming | Yes | Small instances only | High | Rejected for interactive use. |

### 6.5 Bed and fixed items

- **Printable area.** Every band must lie inside the bed shape.
- **Skirt.** When a skirt is enabled, the bed is shrunk by skirt distance plus skirt width.
- **Keep-out zones.** Bed exclusion areas and printer-specific calibration zones apply to the first band (V2).
- **Prime tower.** A fixed or movable item with one full-height hard band, including its brim. Before slicing, Orca only estimates the tower’s size, and the real tower may turn out larger (V12). Until V12 is resolved, the tower’s outline gets a margin.
- **Plate groups.** Parts that may not share a plate (for bed temperature or filament reasons, V2) are partitioned in C++ before nesting. Each group is nested against the plates it may use. The nester itself knows nothing about filaments or bed temperatures.
- **Arranging a selection.** Unselected and locked parts become fixed items with their own profiles, so selected parts can still tuck under them. Fixed parts without a fresh profile need a footprint print too; using their legacy hull instead would let selected parts land in their supports.

### 6.6 Applying results

- Translations and rotations are applied to `ModelInstance` offsets on the UI thread in `ArrangeJob::finalize`, as a single undo snapshot named “Arrange”.
- For objects that only moved, `Print::apply` sees translation-only changes, so slices and supports are kept, and only skirt/brim, prime tower, support merge and G-code re-run (A1′).
- Rotated objects re-slice in the plate’s `Print` as usual. Their footprint profiles were already refreshed and checked before applying (section 6.4).

### 6.7 Cross-object support merging

#### Where it runs

A new print-level step, `psSupportMerge`, runs after every object has finished `posSupportMaterial`, and before the brim step and G-code export. It reads each instance’s support base islands in world coordinates and produces shared support regions owned by the `Print`, not by any one `PrintObject`. Instances of the same object take part too, since their supports conflict the same way.

Running before the brim step lets brim generation see merged regions. If Orca puts a brim around support bases (V3), a merged region gets one brim, using the widest support-brim setting in its cluster. Otherwise each source island would get its own brim, printed into the other object’s support. This makes the brim step depend on `psSupportMerge`. With merging off, the step does nothing and brim output is unchanged (G6).

#### Merge predicate

Arrange and the merge pass call one function, `can_merge_soft(A, B, z_lo, z_hi)`. It returns true only if:

- `support_merge_across_objects` is on;
- A and B have the same merge signature; and
- A and B have identical support layers (same scaled bottom and top heights) among those overlapping `[z_lo, z_hi)`.

Arrange evaluates it over each band pair’s overlapping height range. The merge pass evaluates it at single layers. Evaluating over a range is stricter, so any overlap arrange allows, the merge pass can merge.

#### Algorithm

For each print height where two or more instances have a support layer with the same scaled bottom and top heights:

```text
regions = [(instance, world(support_base_islands(instance, z)))]
clusters = connected components of regions that intersect,
           counting only pairs from different instances that can_merge_soft allows at this layer
for each cluster with 2+ instances:
    merged = union(all regions in cluster)
    emit SharedSupportRegion { z, merged, settings = resolve(cluster) }
    mark those source islands as suppressed for their instances at z
```

During G-code export, each layer prints its shared regions once, filled with the resolved settings, and the owning objects skip their suppressed islands.

#### Eligibility and settings

The merge signature is a hash of:

- The extruder that actually prints the support base, resolved per object rather than taken from the setting. As far as we know, a support filament of “Default” means the object’s own filament, so two objects with the same setting can still use different extruders.
- Support base pattern and line width.

If density or spacing differs, the merged region uses the denser setting. Pairs that `can_merge_soft` rejects are treated as soft-vs-soft collisions in arrange, so they stay apart.

Interface layers are never merged in v1. They count as hard outlines (section 4).

#### Layer alignment

Merging needs both instances to have a support layer with the same bottom and top heights. On the first layer this holds for every object, since the first layer height is plate-wide, but the merge signatures must still match. Above the first layer it typically holds for objects with the same layer height and support Z distances. Support layers can be offset from object layers (support top and bottom Z distance, independent support layer height, raft layers), which is why the predicate compares actual support layer heights instead of layer height settings. Objects with variable layer height merge wherever their support layers happen to coincide.

#### Suppressing islands

Instances of one object share one set of support extrusions, printed with a per-instance offset, so suppression happens at G-code export rather than by regenerating supports.

- For instance *i* at height *z*, `GCode.cpp` asks the `Print`’s shared-region table for the merged regions covering *i*. It skips each support-base extrusion (selected by extrusion role) whose representative point lies inside one, with a bounding-box test first. Interface extrusions are never skipped.
- One instance’s base islands at a layer don’t overlap, so a merged region always contains whole islands. The point test is therefore correct as long as each extrusion lies within a single island, which must hold for every support generator (V7).
- Debug builds assert that each extrusion is entirely inside or entirely outside the region. An extrusion that straddles is clipped by polygon as a fallback.

#### Filling merged regions

Merged regions are filled with the standard support base fill (the normal-support code path) and the resolved settings, whichever generator produced the inputs. Merged tree or organic trunks near the bed become a filled area, which is physically fine. Exposing that fill as a standalone “fill this region with support base” function may need refactoring (see Risks).

#### Conflict checker

The conflict checker applies the same suppression and treats shared regions as their own owner. Otherwise it would report every merge as a conflict.

#### Position in the layer

Proposed: each layer prints its shared regions in the support extruder’s slot, after any tool change into that extruder and before that extruder’s object extrusions, as if they were one more object without a label. This needs the layer loop and tool ordering to handle extrusions that belong to no object (V11). Confirm or revise at the start of M4.

#### G-code labels and cancelling objects

Firmware like Klipper can cancel one labeled object mid-print. If a shared region were labeled as part of one object, cancelling that object would stop printing support under its neighbor.

- Shared regions are emitted outside every object label, in every label mode Orca supports: M486, Klipper’s `EXCLUDE_OBJECT`, Bambu’s M624/M625, and comment-style labels (V8). Code outside labels always prints in each of these schemes.
- Cancelling an object therefore keeps printing shared supports under its neighbor. The cost is some support base printed under the cancelled object.
- Shared regions don’t get a cancellable label of their own, since cancelling one would leave both objects unsupported. They aren’t listed as objects in Bambu’s slice metadata.
- Per-object filament and time statistics don’t include shared regions.

#### Effect on arrange

When merging is enabled, soft-vs-soft pairs that `can_merge_soft` allows are ignored by the collision model, so support bases can overlap and the arranger can place parts closer together.

#### Preview

v1 prints shared regions with the normal support role, so the preview and its legend don’t change. A separate “Shared support” legend entry can come later.

### 6.8 Verification and repair

- **Before applying.** The independent check in section 6.3, after rotated and re-plated items have been re-sliced (section 6.4), is the main safeguard.
- **After slicing.** Orca’s existing G-code conflict check runs as usual, with the suppression rules from section 6.7. A conflict between arranged parts here means a profile didn’t match what printed, most likely a config mismatch in a footprint print (section 6.1) or a brim difference (V3). The pair’s profiles are logged for diagnosis, and a notification lists the pairs and offers a “Re-arrange to fix” action. That action re-places the conflicting parts with all other parts fixed, adding extra spacing for those pairs (doubling from 1 mm, at most three times).

### 6.9 UI

**Arrange settings popup:**

- “Use sliced footprints (supports, brim, raft)”. On by default. Applies to explicit arranges: the Arrange button and its shortcuts. Automatic arranges (on import, paste and plate operations) use the legacy path unless every affected profile is already cached, so imports stay fast.
- “Allow parts under overhangs”. On by default.
- “Vertical clearance under overhangs”, in millimeters, under advanced settings.
- “Nesting engine”: Fast (hulls) or Thorough (concave).
- “Effort”: Low, Medium or High, for Thorough only.
- Band tolerance, under advanced settings.
- “Build footprints in the background”, under advanced settings. Off by default.

**Print settings, Support > Advanced:**

- “Merge overlapping supports between objects”. Off by default.

**Progress dialog stages:** “Slicing for footprints” (per object, with cancel and “Arrange without footprints”), then “Nesting” (showing the best layout so far), then “Checking”.

**Prepare view:** a toggle that draws each part’s first-layer footprint, with hard, soft and brim outlines in different colors and stale profiles hatched.

### 6.10 New configuration keys

| Key | Scope | Type | Default | Notes |
| --- | --- | --- | --- | --- |
| `arrange_footprint_mode` | App | bool | `true` | Use sliced footprints for explicit arranges (section 6.9). |
| `arrange_layer_aware` | App | bool | `true` | Use Z bands; off means one band (shadow). |
| `arrange_z_clearance` | App | float, mm | `1.0` | Floored per pair at twice the larger layer height (section 6.3). |
| `arrange_engine` | App | enum `hulls`, `concave` | `hulls` until M3 is stable |  |
| `arrange_effort` | App | enum `low`, `medium`, `high` | `medium` | Concave engine only. Iteration budget. |
| `arrange_band_tolerance` | App | percent | `10` | `tau` in band compression. |
| `arrange_max_bands` | App | int | `32` |  |
| `arrange_background_profiles` | App | bool | `false` | Build profiles while idle (section 6.1). |
| `support_merge_across_objects` | Print (process) | bool | `false` | Changes G-code. Saved in 3MF. Also read by arrange, through `can_merge_soft`. |

Arrange settings live in app config because they only change positions. Merging is a print setting because it changes G-code and has to travel with the project. Arrange reads it too, because it decides which supports may overlap.

---

## 7. Performance targets

These are starting targets to measure against, not measurements.

| Stage | Target |
| --- | --- |
| Footprint print (slicing through supports, plus brim) | No slower than the same steps in a normal slice; reported per object |
| First arrange on a fresh plate | Measured in M0 on the fixtures; sets the concurrency default |
| Footprint extraction, after slicing | Under 50 ms per object |
| Band compression | Under 10 ms per object |
| Backend A, 50 parts | Under 1 s |
| Backend B | Medium effort about 3 s for 50 parts on a reference machine; first valid layout under 1 s for 50 parts or fewer |
| Independent check | Under 200 ms for 50 parts |
| Rotation re-check | One footprint print per object and new rotation, cached afterwards |
| Support merge pass | Under 5% of G-code export time |
| Profile memory | Under 50 MB per 100 parts (bands only; no per-layer geometry kept) |

---

## 8. Compatibility

- **Projects.** Upstream 3MF files open unchanged. Fork 3MF files contain one new print key; how upstream Orca handles an unknown key when opening them is to be checked (V9).
- **G-code.** With merging off, the only effect of the fork is part positions. G-code for the same positions matches upstream apart from the version header and the config block, which lists the fork’s new print key (G6).
- **Command line.** Orca’s CLI arrange option gains a flag to use sliced footprints. The CLI always runs at a fixed effort, so its results are deterministic. This is optional, but makes automated testing easier.

---

## 9. Testing

### Unit and property tests (Catch2, under `tests/`)

- Band compression keeps the invariant: every layer is contained in its band, in outline and in height. Property-tested over a generated corpus of meshes and support, brim and raft settings, since G5 rests on it.
- Collision checks are symmetric and respect the hard/soft/brim table and the Z clearance, including the boundary case of a gap exactly equal to `c`.
- The height-range sweep finds every band pair within `c`, including parts with different layer heights.
- `can_merge_soft` over a range is never more permissive than at any single layer in that range (property test).
- Merge clustering: each merged region contains all of its inputs, and every suppressed island is covered by exactly one shared region.
- Suppression: every skipped extrusion lies inside a shared region, no interface extrusion is skipped, and each support generator keeps every base extrusion within one island (V7).
- Eligibility and settings resolution follow section 6.7. Two objects with a “Default” support filament but different object filaments don’t merge.
- With support brims, a merged region gets exactly one brim, and no brim is printed inside it.
- Determinism: the same input arranged twice at a fixed effort gives the same layout, and the seed is unchanged after the project is saved and reopened.
- `LayoutValidator` catches deliberately injected faults, such as an offset or orientation error at the C ABI.
- Labels: in each label mode, parse the G-code and check that no shared-region line falls inside an object label block.

### Fixture scenes (3MF)

| # | Scene | Checks |
| --- | --- | --- |
| 1 | Several parts with organic supports, placed close together | First-layer conflicts (G1); merging (G4) |
| 2 | Mushroom-shaped parts with short parts nearby | Tucking under overhangs (G2); Z clearance |
| 3 | L- and U-shaped parts | Concave nesting (G3) |
| 4 | Objects with different layer heights and variable layer height | Height-range comparison; merge predicate |
| 5 | More parts than fit on one plate | Overflow to new plates; plate groups |
| 6 | Multi-material with a prime tower | Fixed items |
| 7 | Brim ears, painted ears and mixed brim types | Footprint-print brim against the printed brim (V3) |
| 8 | Rafts | Soft outlines in the first band |
| 9 | Objects off the plate, across its edge, and overlapping each other | Footprint prints don’t depend on plate state |
| 10 | Same layer height, different support Z distances and independent support layer height | Arrange and the merge pass agree |

### Property test

Generate random parts and settings, arrange, slice, and require that the G-code conflict check reports nothing, apart from parts the nester explicitly listed as unplaced.

### Regression

CI slices the fixture set with every new feature off and compares the G-code against an upstream build from the merge-base commit, after stripping the version header and the config block (G6). The list of stripped lines lives in the test, so any other difference fails it.

### Performance

CI benchmarks for the targets in section 7, with thresholds that fail the build on large regressions.

### Physical prints

Print the fixture scenes on at least one bed-slinger and one CoreXY printer. Confirm that merged supports remove cleanly, and that fixture 2’s parts don’t fuse at the default Z clearance. Test cancelling one object mid-print on a Bambu printer (M624/M625), a Klipper printer (`EXCLUDE_OBJECT`) and a Marlin or Prusa printer (M486), and confirm shared supports keep printing.

---

## 10. Milestones

| Milestone | Scope | Exit criteria |
| --- | --- | --- |
| M0: Plumbing | Resolve V1, V2, V3, V4, V5, V9, V10 and V12. Footprint prints (step-limited, concurrent), profile builder and cache, footprint overlay. | Profiles shown correctly for all fixtures, including fixture 9; first-arrange time measured on the fixtures; no change in arrange behavior; section 12.1 updated. |
| M1: First-layer footprints | Backend A inside the existing pipeline, one convex polygon per item (hull of shadow, first-layer soft outline and brim); existing brim inflation disabled for profiled items; `LayoutValidator` for single-band profiles. | No first-layer conflicts on fixtures 1, 7, 8 and 9; every existing arrange constraint from V2 still holds; every layout passes the independent check (G5). |
| M2: Z bands | Banded no-fit polygons with Z clearance in backend A; `LayoutValidator` extended to bands. | Fixture 2 tucks short parts under overhangs at the configured clearance; density gain over M1 measured for several `tau` values. |
| M3: Concave engine | Spike on composite items first (V6). Rust crate, effort budget, determinism, C ABI, build integration. | Denser than backend A on fixtures 2 and 3 at Medium effort; deterministic across runs and across save and reopen; passes the independent check. |
| M4: Support merging | Resolve V7, V8 and V11. `psSupportMerge` before the brim step, shared predicate, per-instance suppression, standalone fill, brim around merged regions, labels, conflict checker. | Fixtures 1 and 10 print with touching support bases and no conflicts; label tests pass in every mode. |
| M5: Repair and polish | Local re-arrange action, notifications, Fill Bed with footprints, background profiles, docs. | Property test passes on a large random set. |

M1 is useful on its own and is the best candidate to offer upstream. It leaves libnest2d unchanged, which keeps the patch small.

---

## 11. Maintaining the fork

- **Isolation.** New code lives in new directories (`src/libslic3r/FootprintArrange/`, `src/libslic3r/Support/SupportMerge.*`, `src/rust/`) and the `Slic3r::footprint` namespace. Hooks in existing files stay small and are marked with `// FORK:` comments to make rebases easier.
- **Rebasing.** Rebase on upstream `main` every two weeks. CI builds both the fork and plain upstream from the same commit.
- **Feature flags.** Every feature can be switched off at runtime, and the Rust backend can be left out at build time.
- **Rust toolchain.** Pin the Rust version in the dependency build for Windows, macOS and Linux. Vendor crates with `cargo vendor` so offline builds, such as Flatpak, still work.
- **Patched dependencies.** The jagua-rs composite-item patch lives in the vendored copy, pinned to a specific jagua-rs version, and is offered upstream.
- **Upstreaming.** Offer M1 and any conflict-checker improvements upstream as separate, self-contained pull requests.

---

## 12. Risks and open questions

### 12.1 Items to verify

| ID | Item | When | If false |
| --- | --- | --- | --- |
| V1 | A1′: support and brim geometry don’t depend on XY position or on other objects (except brim clipping), and XY moves keep `posSlice` through `posSupportMaterial` valid, for every support type. | M0 | Profiles built at a canonical position are wrong for that support type: exclude it from footprint mode (legacy shape), and moves on sliced plates are no longer cheap for it. |
| V2 | What current Orca arrange does: brim inflation, plate grouping by bed temperature and filament, calibration keep-out, alignment modes, wipe tower, locked plates, rotation steps, sequential mode. | Before M0 | Update section 2.1 and the M1 scope. |
| V3 | A brim generated for one object alone contains the brim printed on the plate; whether Orca already resolves brim-on-brim overlap; whether Orca generates brim around support bases, and whether that brim can be generated separately from the body brim. | M0 | If not a superset, grow the brim by a margin or fall back to estimating it. If overlap isn’t resolved, brim vs brim keeps colliding (the default). If support brim can’t be separated, the whole brim counts as body brim, which blocks first-layer merging wherever support brims are on. |
| V4 | Whether Orca has PrusaSlicer’s newer arrange (`src/libslic3r/Arrange/`, `arr2`), and which directory and namespace names are free. | Before M0 | Rename directories; revise backend A’s integration points. |
| V5 | Which per-plate settings affect geometry (including bed type, if auto brim width depends on it), and how the plate assembles an object’s config, so footprint prints can reuse it. Also whether a `Print` can run outside a `PartPlate` (the CLI suggests it can). | M0 | Footprint prints need their own config assembly, with a higher risk of mismatch. |
| V6 | jagua-rs: item model (single simple polygon?), whether its polygon simplification is conservative, bin-packing support, threading model. | M3 spike | Fall back to option C. |
| V7 | For each support generator (normal, tree, organic): every base extrusion lies within one island, roles distinguish base from interface, and a standalone base fill is feasible. | M4 start | Clip extrusions by polygon instead of the point test; limit merging to generators that qualify. |
| V8 | In every label mode (M486, `EXCLUDE_OBJECT`, M624/M625, comments), code outside labels always prints. | M4 | Find another way to keep shared regions printing, or disable merging for that label mode. |
| V9 | How upstream Orca treats an unknown print key when opening a fork 3MF: ignored, warning, or error. | M0 | Document the behavior; consider stripping the key when it’s at its default. |
| V10 | Which object steps support generation depends on in Orca, and whether slicing, supports and brim can run without the remaining object steps. | M0 | If supports need perimeters, footprint prints run those too and cost more; revisit the concurrency default and background profiles. |
| V11 | Whether the layer loop and tool ordering can emit extrusions that belong to no object, and where. | M4 start | Revise the proposed position in the layer (section 6.7). |
| V12 | How Orca sizes the prime tower before slicing, and whether the real tower can exceed that size. | M0 | Keep a margin on the tower’s outline, sized from measurements. |

### 12.2 Risks

| Risk | Impact | Mitigation |
| --- | --- | --- |
| A1′ is false for some support type (for example, a generator that avoids bed exclusion zones) | Profiles wrong for that type | Verify in M0 (V1); exclude that type from footprint mode; the post-slice conflict check catches the rest. |
| A footprint print’s config differs from the plate’s | Profiles silently wrong; conflicts after slicing | Build config through the plate’s code path (V5); include it in the cache key; conflict check and re-arrange action. |
| Composite items on jagua-rs are harder than expected | M3 slips | Keep backend A as default; fall back to option C (raster). |
| Support fill code can’t easily fill an arbitrary merged region | M4 slips | Refactor into a standalone fill function; limit v1 to base and raft layers. |
| A support extrusion spans more than one island | Suppression skips too much or too little | Debug assertion; clipping fallback (V7). |
| Footprint-print brim differs from the real brim | Rare conflicts | V3; the conflict check and re-arrange action catch the rest. |
| Support brim can’t be separated from body brim (V3) | No first-layer merging where support brims are on | Generate body and support brims separately; otherwise document the limit. |
| Footprint prints need more object steps than planned (V10) | Slower first arrange | Measure in M0; concurrency and background profiles. |
| First arrange on a fresh plate is slow (minutes on large plates with tree or organic supports) | Poor first impression | Explicit arranges only; concurrent footprint prints; optional background profiles; profile cache; per-object progress; cancel; “Arrange without footprints”. |
| Z clearance default is wrong | Parts fuse, or tucking rarely happens | Configurable; validated by fixture 2’s physical print. |
| Rust in the build burdens contributors and packagers | Slower adoption | Build flag to leave it out; backend A works without it. |
| Maintaining a patched jagua-rs | Rebase work on jagua-rs updates | Pin the version; offer the extension upstream. |
| License compatibility | Distribution risk | Orca is AGPL-3.0, jagua-rs is MPL-2.0, sparrow is MIT. These are generally considered compatible, but get a proper review before shipping. |
| Cancel-object behavior differs by firmware | Unsupported overhangs after a cancel | Emit shared regions outside object labels; test each label mode (V8). |
| Very large plates (200+ parts) | Slow arrange | Band cap, shadow-first checks, effort levels, wall-clock cap. |

### 12.3 Open questions

- Should support merging default to on once it’s proven? It changes G-code, so off is safer for a first release.
- Should background profiles default to on once their idle CPU cost is measured?
- Should brims merge too? They cause the same conflicts and could reuse the merge pass in v2.
- Which objectives to expose: centered, corner-aligned, fewest plates, or shortest travel?
- Do any per-plate settings actually change geometry, and how often does arrange move parts between plates with different settings (V5)?
- Merged regions use one fill whatever generator produced them. Should the base-pattern requirement be dropped from the merge signature?

---

## 13. Alternatives considered

| Alternative | Why not |
| --- | --- |
| Full 3D packing with a “rest on the bed” constraint | With orientation fixed and every part on the bed, it’s the same problem as per-layer bands. It adds mesh collision cost and needs supports converted to solids. |
| Plugin instead of a fork | Out of scope by requirement. Also, Orca’s plugin host API is read-only and can’t move parts. |
| Plate-level support generation after arranging | Most complete, since supports could avoid or land on neighbors, but every move would re-run support generation. Deferred to future work. |
| Keep convex hulls but add supports to them | Cheap, and close to M1, but still can’t tuck parts under overhangs or nest concave parts. |
| Exact solvers | Only practical for small part counts; not interactive. |
| Pre-arrange slicing in the plate’s own `Print` | Orca won’t slice objects across a plate boundary or off the plate, which is when Arrange is used; background slicing handles one plate at a time. Footprint prints cost one extra slice per object, once. |
| Exact per-layer check before applying | Can’t find collisions the bands miss (bands contain every layer), can’t recover space lost to coarse bands, and needs per-layer geometry in memory. |
| Wall-clock time budget for the concave engine | Different machines and loads run different numbers of iterations, so layouts aren’t reproducible. |
| Regenerating supports per instance to remove merged islands | Specific to each support generator, and breaks the sharing of support extrusions between instances. |

---

## Appendix A: Code locations

These paths reflect the Prusa-lineage layout Orca inherits. Verify each against current `main` before starting (V4).

| Area | Location |
| --- | --- |
| Arrange core | `src/libslic3r/Arrange.{hpp,cpp}` |
| Arrange jobs (GUI) | `src/slic3r/GUI/Jobs/ArrangeJob.{hpp,cpp}`, `FillBedJob.{hpp,cpp}` |
| Nesting library | bundled libnest2d |
| Print pipeline | `src/libslic3r/Print.{hpp,cpp}`, `PrintObject.cpp`, `PrintApply.cpp` |
| Layers | `src/libslic3r/Layer.{hpp,cpp}` |
| Supports | `src/libslic3r/Support/` (tree support, support parameters, and so on) |
| Brim | `src/libslic3r/Brim.cpp` |
| G-code | `src/libslic3r/GCode.cpp` |
| Conflict checking | `src/libslic3r/GCode/ConflictChecker.{hpp,cpp}` |
| Plates | `src/slic3r/GUI/PartPlate.{hpp,cpp}` |
| Background slicing | `src/slic3r/GUI/BackgroundSlicingProcess.{hpp,cpp}` |

## Appendix B: References

- PrusaSlicer issues on arrange ignoring supports and brims: [#9157](https://github.com/prusa3d/PrusaSlicer/issues/9157), [#9891](https://github.com/prusa3d/PrusaSlicer/issues/9891), [#11133](https://github.com/prusa3d/PrusaSlicer/issues/11133), [#11203](https://github.com/prusa3d/PrusaSlicer/issues/11203), [#13681](https://github.com/prusa3d/PrusaSlicer/issues/13681), [#14795](https://github.com/prusa3d/PrusaSlicer/issues/14795).
- Gardeyn, Vanden Berghe, Wauters, “An open-source heuristic to reboot 2D nesting research”, European Journal of Operational Research. [arXiv:2509.13329](https://arxiv.org/abs/2509.13329).
- jagua-rs, collision detection engine for 2D irregular cutting and packing (MPL-2.0): [github.com/JeroenGar/jagua-rs](https://github.com/JeroenGar/jagua-rs).
- sparrow, nesting heuristic built on jagua-rs (MIT): [github.com/JeroenGar/sparrow](https://github.com/JeroenGar/sparrow).
- Abrahamsen, Miltzow, Seiferth, “Framework for ∃R-Completeness of Two-Dimensional Packing Problems”. [arXiv:2004.07558](https://arxiv.org/abs/2004.07558).
- OrcaSlicer plugin system documentation, for the plugin alternative: [orcaslicer.com/wiki](https://www.orcaslicer.com/wiki/developer_reference/plugin_development/plugin_development.html).

## Appendix C: Revision history

| Revision | Date | Changes |
| --- | --- | --- |
| 1 | 22 October 2026 | Initial draft. |
| 2 | 5 December 2026 | Footprint prints replace slicing in the plate’s `Print` (6.1). Brim taken from Orca’s brim step instead of estimated (6.2). Z clearance for layer-aware collisions (6.3). Exact per-layer check replaced by an independent band check, with rotated and re-plated items re-sliced before applying (6.3, 6.4). One merge predicate shared by arrange and the merge pass, comparing actual support layer heights (6.7). Iteration-based effort budget and content-based seed (6.4, G7). Composite items in the Rust crate (6.4). Per-instance suppression at G-code export, standalone fill, conflict checker changes (6.7). Bambu M624/M625 labels (6.7). Normalized G6 comparison (9). Backend A moved into the existing pipeline; M1 needs no libnest2d change (6.4). Namespace `Slic3r::footprint`. Verification items (12.1). |
| 2.1 | 5 December 2026 | Brim around supports counts as soft, and `psSupportMerge` runs before the brim step so a merged region gets one brim (4, 6.2, 6.7). Footprint prints are step-limited, run two at a time, and can optionally run in the background (6.1, V10). Merge signature uses the resolved support extruder (6.7). Proposed position of shared regions in the layer (6.7, V11). Prime tower margin (6.5, V12). `LayoutValidator` moved to M1 (10). Bed type added to V5. Flowchart: legacy arrange applies its result; brim runs after the merge (5). Base updated to `OrcaSlicer/OrcaSlicer` after v2.5.3. |
