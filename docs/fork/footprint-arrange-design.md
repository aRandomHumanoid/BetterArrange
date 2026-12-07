# Footprint-aware arrange and cross-object support merging

**Design doc for a strict OrcaSlicer fork**

|  |  |
| --- | --- |
| Status | Draft for review (revision 2.4) |
| Date | 22 October 2026 |
| Revised | 5 December 2026 (see Appendix C) |
| Base | [OrcaSlicer/OrcaSlicer](https://github.com/OrcaSlicer/OrcaSlicer) `main`, after v2.5.3 (28 November 2026); pin to a specific commit before M0 |
| Scope | Fork only, no plugin API |
| Owner | TBD |

Items marked **(V1)**, **(V2)** and so on depend on facts not yet checked against the current Orca source. Section 12.1 lists them, with when each must be resolved and what changes if it turns out false.

---

## 1. Summary

Orca’s auto-arrange places each part using the convex hull of its whole shadow on the bed. It allows for supports only as a fixed margin chosen by support type, ignores brims and rafts, can’t nest concave parts into each other, and can’t put a short part under a tall part’s overhang. The result is wasted bed space in some cases and G-code path conflicts in others.

This fork replaces that with arrangement driven by sliced geometry. Each object is sliced once, on its own, its real printed footprint (body, supports, brim, raft) is captured per height band, and a new nesting engine places parts so that nothing collides at any height. A second feature merges overlapping supports from different objects into a single printed region per layer, so supports can share space instead of forcing parts apart.

The fork delivers four features:

1. **Sliced footprints.** Arrange uses what will actually be printed, not the mesh outline.
2. **Layer-aware collisions.** Z bands let short parts sit under self-supporting overhangs, with a vertical clearance.
3. **Concave nesting.** A jagua-rs/sparrow-based engine nests parts into each other’s gaps.
4. **Cross-object support merging.** Overlapping support bases print as one region instead of conflicting.

---

## 2. Background

### 2.1 Current behavior

Checked against upstream commit `4d714aa04` (V2, V4).

- **Code.** Arrange is the old Prusa-lineage code (`Slic3r::arrangement`, `ArrangePolygon`) with many Bambu and Orca additions. PrusaSlicer’s newer arrange rewrite isn’t present.
- **Item shape.** Each item is the convex hull of the object’s model parts projected onto the bed (`ModelObject::convex_hull_2d`), outer contour only. libnest2d’s no-fit-polygon placer (`deps_src/libnest2d/`) places the items and handles convex shapes only.
- **Spacing.** A user-set spacing grows every item by half of it. With spacing on “auto” (0), each item instead gets a margin chosen by support type: 1 mm without supports, 6 mm with normal supports, 24 mm with tree or organic supports, and 12 mm for every item if any item uses tree supports. The field holding this margin is called `brim_width`, but no brim setting is read, and a code comment says brims may overlap.
- **Supports, rafts and brims** aren’t part of the arrange shape. The support-type margin is the only allowance for them.
- **Rotation** is off by default. When on, arrange starts each item at its minimum-area bounding-box angle and tries 0°, 45°, 90° and 135° from there. “Align to Y axis” can also rotate items.
- **Plate rules.** Which parts may share a plate is decided by penalties during plate selection, which depend on placement order. Filament temperature classes must be compatible, and with “Allow multiple materials on same plate” off, extruder sets must nest. Bed temperature is only a sort key.
- **Keep-out zones** are fixed virtual items: bed exclusion areas, per-nozzle exclusion volumes with height ranges, the wrapping-detection area, the extrusion-calibration strip on supported printers, IDEX zones and belt strips. The wipe tower is also a fixed virtual item; arrange never moves it.
- **Scope.** Arrange covers every unlocked plate, or one plate; it ignores the selection. Fill Bed copies one instance around the other parts on its plate.
- **Triggers.** Explicit: the Arrange button, A and Shift+A, the plate menu and icon, and the CLI. Automatic: cloning (with the auto-arrange preference on) and adding a sample model. Import and paste don’t arrange; they place parts with a grid search.
- **Sequential mode** has its own spacing, bed margin and height rules.

### 2.2 Why it matters

Parts arranged close together regularly end up with overlapping supports, which Orca reports as G-code path conflicts. A user-set spacing replaces the support margin entirely, so any spacing smaller than the supports’ reach produces conflicts. Conversely, the fixed tree-support margin wastes space around parts whose supports are small, and it applies to every part on the plate as soon as one part uses tree supports. Overlapping brims don’t conflict, because Orca clips brims against neighbors, but they lose adhesion area. The problem has been reported repeatedly in the PrusaSlicer lineage Orca inherits from (see Appendix B), and the main upstream response so far has been the conflict warning rather than a change to arrange.

Supports can’t simply overlap because each object’s supports are generated and extruded independently. Overlapping support islands within one object are unioned before toolpaths are generated, but the same overlap across two objects is extruded twice.

### 2.3 The key enabler

Profiles are extracted from a private, single-object slice (section 6.1), so they don’t depend on the state of the plate. Once built, a profile is cached and reused across arranges, so arrange can try many layouts against cached geometry.

This is sound because, as long as a part’s footprint lies inside the bed, nothing position-dependent changes what it prints: normal supports and brims are only clipped by the bed edge and exclusion volumes, which removes geometry, and other objects only clip brims (V1, V3). A profile generated with that clipping disabled therefore contains what will print at any position inside the bed. Tree and organic supports are the exception at the edge: they route around the bed border rather than being cut by it, so a part whose support would reach past the edge can print support where its footprint has none (measured: 0.1 mm² on the first layer for a cap 5 mm past the corner). Arrange keeps every footprint inside the bed, so this never arises in an arranged layout; the tests check both cases (`tests/fff_print/test_footprint.cpp`).

> **Assumption A1′ (verified, with exceptions):** an object’s support and brim geometry at any bed position is contained in the geometry generated at a canonical position with bed clipping and exclusion volumes disabled. Exceptions: brim width rounding and the first-layer walls of tree supports use the *first* object’s brim flow, and the plate’s prime tower changes how support layers are normalized. Footprint prints take those plate-level inputs explicitly (section 6.1). (A “Default” support filament depends on every object’s extruders only for trimming around per-filament exclusion volumes, which only removes geometry.)

Moving an instance in XY keeps its slices, perimeters and infill, but not always its supports. `PrintObject::set_instances` re-runs tree and organic supports when the object’s first instance moves, and every support type when bed exclusion volumes are configured. Belt printers re-slice every object on any move (V1). Applying an arrangement to a plate that’s already sliced is therefore cheap for normal supports, and costs one support pass per moved object for tree and organic supports.

### 2.4 Related work

Checked on 6 December 2026. Nothing found combines these features, but parts of the plan overlap with work in progress:

| Work | Status | Overlaps with | Differs from this plan |
| --- | --- | --- | --- |
| [Bambu Studio #13037](https://github.com/bambulab/BambuStudio/pull/13037): raster nester with real outlines and holes. It also slices each object that can get supports on its own and arranges around the top view of its supports, cached. About 1,800 added lines. | Open since 7 November 2026, not yet reviewed; Bambu Studio only | Footprint prints and M1; option C | One outline for all heights, so no tucking under overhangs. Brim isn’t mentioned. Its supports-only slice skips perimeters, which Orca’s tree supports read (V10). No merging. |
| [Bambu Studio #12119](https://github.com/bambulab/BambuStudio/pull/12119) and its Orca port [#16429](https://github.com/OrcaSlicer/OrcaSlicer/pull/16429): a sparrow (Rust) second pass on true outlines, with holes and free rotation, kept only when it saves plates. About 6,300 added lines. | #12119 open since October 2026; #16429 closed on 26 November 2026 until Bambu Studio merges | Backend B, the Rust crate and its build integration | Mesh outlines only; no supports or brims. |
| Branches `pr/arrange-support-needed` and `pr/arrange-support-directional` on the fork of Orca contributor Art-Porto, who offered to fix [#11829](https://github.com/OrcaSlicer/OrcaSlicer/issues/11829) | Unpublished, from 16 November 2026; no pull request | M1’s aim: stop giving every part the tree-support margin | Estimated margins by support type and side, not sliced geometry. |
| Orca issues [#11829](https://github.com/OrcaSlicer/OrcaSlicer/issues/11829), [#17595](https://github.com/OrcaSlicer/OrcaSlicer/issues/17595), [#7517](https://github.com/OrcaSlicer/OrcaSlicer/issues/7517) | Open | Demand for G1 and G4 | On #17595 a contributor calls overlapping supports from separate objects a known limitation. |

No other slicer was found to arrange around real supports or to merge supports across objects; users have asked for both in the PrusaSlicer and Cura communities.

What this means for the plan:

- **Backend B** is chosen by measured packing quality, not by what Orca adopts. M3 starts with a benchmark of the candidates, including sparrow as in #12119 and the raster nester from #13037, and height bands go into the winner (section 6.4, “Choosing the engine”).
- **M1** solves the same problem as Art-Porto’s planned fix and the support part of #13037. Coordinate on #11829 before offering M1 upstream.
- **#13037’s per-object support slicing** is the same idea as footprint prints. Compare its supports-only slice with a full footprint print on tree supports, given V10.
- **Review code quality before reusing any of it.** None of this work has been reviewed or merged upstream, and the two pull requests are large. Before building on a pull request or branch, review it the way an upstream reviewer would: against Orca’s conventions (`AGENTS.md`), for tests, for licence, for unnecessary code, and for how much it changes shared files.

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
- Sequential (“by object”) printing and belt printers. Both keep the existing arrange path; belt slicing depends on position, so profiles can’t be reused.
- Arranging a selection while other parts stay fixed. Arrange ignores the selection today; adding it is future work (section 6.5).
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
| Hard outline | Part body, and every support extrusion that isn't plain base: interfaces, transitions, ironing, and base the generator lowered under contact layers out of step with it. Collides with everything. |
| Soft outline | Plain support base: base extrusions at their layer's own height, including raft base and support brims, which Orca generates as part of the support itself. This is exactly what the merge pass can print once (section 6.7). Collides with hard outlines and body brims, and with other soft outlines unless merging is allowed for that pair of bands (section 6.7). |
| Brim outline | The brim around the object’s body, as generated for that object alone. First band only. Collides with hard and soft outlines, but not with other brims (section 6.3). |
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
    G --> H["Print::apply keeps slices; re-runs moved tree supports, brim, prime tower"]
    H --> I["psSupportMerge (if enabled)"]
    I --> J["G-code export + ConflictChecker"]
    J -- conflicts --> K["Notification with Re-arrange action"]
    J -- clean --> M["Done"]
```

### Components

New code uses the `Slic3r::footprint` namespace. The Prusa-lineage `Arrange.hpp` already uses `Slic3r::arrangement`, so reusing that name would mix fork and upstream types. The namespace and the directory names below are confirmed free (V4).

| Component | Location | Status | Responsibility |
| --- | --- | --- | --- |
| `FootprintProfile`, `FootprintBuilder` | `src/libslic3r/FootprintArrange/Footprint.{hpp,cpp}` | New | Run footprint prints, extract and compress profiles, cache by key. |
| `BandedCollision` | `src/libslic3r/FootprintArrange/BandedCollision.{hpp,cpp}` | New | Pairwise collision rules for banded outlines, Z clearance, and the shared `can_merge_soft` predicate. |
| `LayoutValidator` | `src/libslic3r/FootprintArrange/LayoutValidator.{hpp,cpp}` | New | Independent Clipper-based check of a proposed layout. |
| Backend A | `src/libslic3r/ModelArrange.cpp`, `Arrange.cpp`, `deps_src/libnest2d/` | Modified | Profile-derived shapes inside the existing pipeline; banded NFP hook in `calcnfp`. |
| `INester`, backend B adapter | `src/libslic3r/FootprintArrange/Nester*.{hpp,cpp}` | New | Interface and C++ side of the concave engine. |
| Rust nesting crate | `src/rust/footprint_nester/` | New | Composite items on a patched jagua-rs, sparrow-style search, effort budget, C ABI. |
| Arrange job | `src/slic3r/GUI/Jobs/ArrangeJob.{hpp,cpp}` | Modified | Footprint prints, profile collection, rotation and plate re-checks, apply, undo snapshot. |
| Support merge | `src/libslic3r/Support/SupportMerge.{hpp,cpp}` | New | Cluster and merge overlapping support bases across instances. |
| Print pipeline | `src/libslic3r/Print.{hpp,cpp}` | Modified | Footprint-print entry point (section 6.1); new print step `psSupportMerge`; shared-region table. |
| G-code | `src/libslic3r/GCode.cpp` | Modified | Emit shared support regions outside object labels; skip suppressed support-base extrusions per instance. |
| Conflict checker | `src/libslic3r/GCode/ConflictChecker.{hpp,cpp}` | Modified | Apply the same suppression; treat shared regions as their own owner. |
| UI | Arrange settings popup, Prepare view | Modified | Toggles, progress stages, footprint overlay. |

---

## 6. Detailed design

### 6.1 Pre-arrange slicing

When footprint mode is on and arrange is triggered explicitly (section 6.9), `ArrangeJob` first makes sure every object involved has a fresh profile. For Fill Bed, that includes the other parts on the plate, which act as fixed items (section 6.5).

- **Footprint prints.** For each object without a fresh profile, the job builds a private `Print` holding a one-object model: the object with a single instance at a canonical position, with its rotation, scale and mirror unchanged. A fork entry point on `Print` runs the object steps that supports depend on, then supports, then calls `make_brim` directly. It extracts the profile and destroys the `Print`. This never touches the plate’s `Print` or `BackgroundSlicingProcess`, so it works when objects are off the plate, across its boundary or overlapping each other, and on any plate.
- **Steps.** Supports read perimeters and the surface types set by prepare-infill. Normal supports also read infill when thick bridges and independent support layer height are both on (V10). So a footprint print runs slicing, perimeters and prepare-infill (plus infill in that case) before supports: most of a normal slice. Orca has no way to stop `Print::process()` early for FFF, and its step methods are private, hence the fork entry point. `make_brim` needs the first-layer extruder (which comes from the perimeters), the print’s extruder list and the support’s first layer; the entry point passes these in. `PrintObject::generate_support_preview` isn’t usable: it skips perimeters, so its supports differ from a real slice.
- **Clipping turned off.** The footprint print uses an oversized bed, no exclusion areas or collision volumes, and plate origin zero, so no position-dependent clipping happens. On the real plate that clipping only removes geometry (section 2.3), so the profile is conservative.
- **Plate-level inputs.** Some geometry depends on the plate, not the object (V5), so the footprint print takes these as inputs, and all of them go into the cache key:
  - whether the plate prints a prime tower: `Print::apply` normalizes the config per print, and a printed tower turns `independent_support_layer_height` off, which changes support layering. The footprint print turns its own tower off, so it sets that key to what the plate would get;
  - Orca’s Bambu-printer flag, which picks nozzles on multi-nozzle printers;
  - per-extruder filament info, for printers with more than one extruder.

  Brim width rounding and tree-support first-layer walls use the *first* object’s brim flow. That can differ only when objects on a plate use different first-layer line widths or nozzles; M1 corrects the brim outline by the difference at arrange time instead of re-slicing.
- **Why not the plate’s `Print`.** Orca doesn’t slice objects that sit across a plate boundary and doesn’t assign off-plate objects to any plate, which is exactly the state in which people press Arrange. Background slicing also handles only one plate at a time.
- **Config.** A footprint print must get exactly the config the object would get on its plate, including per-object overrides and any per-plate settings that affect geometry. Build it with the same code path the plate uses: the plate-config merge done before background slicing, per-plate filament maps, and the printer flags `Print` carries (V5). Include it in the cache key (section 6.2). Libslic3r’s tests already build and process a `Print` without any plate. A mismatch here makes profiles silently wrong; the post-slice conflict check (section 6.8) is the backstop.
- **Execution.** Runs off the UI thread, with up to two footprint prints at once by default. Each `Print` already runs in parallel internally, but small objects don’t keep every core busy. The limit drops to one when available memory is low, and the default is tuned from M0 measurements. Auto brim width reads process-wide tables the GUI writes (print speeds and material data), so the brim step of footprint prints runs one at a time against a snapshot of those tables. The dialog shows per-object progress and a cancel button. Cancelling leaves the layout unchanged and keeps the profiles already built. The dialog also offers “Arrange without footprints”, which runs legacy arrange.
- **Reuse.** Profiles are cached by key across arranges. Instances of one object share a profile, so cost scales with unique objects, not instances. On a plate whose objects all have fresh profiles, arrange starts immediately.
- **Cost.** The first arrange of an object pays for most of a slice on its own, and the plate’s real slice later repeats that work. Later arranges are cheap. On a fresh plate with many unique objects that use tree or organic supports, the first arrange can take minutes, not seconds; M0 measures this on the fixtures.
- **Background profiles (optional).** With `arrange_background_profiles` on, footprint prints run at low priority while the app is idle, after objects are added or their settings change, so an explicit arrange usually finds profiles ready. Any edit cancels the affected background work. Off by default until M0 measurements show the idle CPU cost is acceptable.
  - As built (M5): `GUI::FootprintPrefetch` (`Jobs/FootprintRequests.{hpp,cpp}`), switched by "Slice footprints in the background" in the arrange popup (app config `arrange/background_profiles`, off by default).
    - **When it runs.** Each `Plater::priv::update()` cancels the running work and restarts a 2 s timer. When it fires, every printable instance on a plate requests its footprint with its plate's config, on the main thread as `ArrangeJob` does. Prints by object and belt printers are skipped.
    - **How it builds.** One background thread builds what the cache lacks, inside a one-thread TBB arena, so it uses one core.
    - **Cancelling.** An arrange or Fill Bed cancels it, and waits for it, before slicing its own footprints.
    - **Measured** in the app: three tree-supported parts footprinted in the background in 4.7 s, after which Arrange took 0.28 s in all, slicing nothing.
- **Multiple plates.** Profiles are built with the config of the plate the object is on. If the nester moves a part to a plate whose geometry-relevant settings differ, that part is re-sliced for the new plate before the layout is checked, and re-placed if needed, exactly like a rotated part (section 6.4).
- **Fallback.** If a footprint print fails for an object (for example, a non-manifold mesh or an invalid config), that object falls back to its legacy shape and the job shows a warning. Objects larger than the bed are reported as unplaced by the nester.
- **Later optimization (not v1).** Profiles could also be read from a plate `Print` that’s already sliced through supports, relying on A1′. A profile read this way must be identical to one from a footprint print, or determinism (G7) breaks.

### 6.2 Footprint extraction

#### Data model

```cpp
namespace Slic3r::footprint {

// Heights are scaled coord_t (rounded, not truncated), so layers of different objects compare exactly.
struct FootprintBand {
    coord_t     z_lo, z_hi;   // bottom of the lowest layer to top (print_z) of the highest
    ExPolygons  hard;         // body + support interface
    ExPolygons  soft;         // support base + raft, including support brims
    ExPolygons  brim;         // brim around the body; band 0 only
    Polygon     hard_hull;    // convex hull of hard and brim, for backend A
    Polygon     soft_hull;
};

struct FootprintProfile {
    std::vector<FootprintBand>  bands;            // bottom up; bands[0] is the first layer
    ExPolygons                  shadow;           // union of all outlines (first-pass test)
    BoundingBox                 bbox;
    std::vector<std::pair<coord_t, coord_t>>
                                support_layers;   // [bottom, top] of every support and raft layer, sorted
    coord_t                     max_layer_height; // for the Z clearance floor
    // Added by later milestones: merge_signature (M4, section 6.7) and content_hash (M3 seeds).
};

} // namespace Slic3r::footprint
```

#### Sources for each layer

All geometry is read in object-local coordinates from the footprint print.

- **Hard:** `Layer::lslices` for each object layer, grown by the fuzzy skin thickness when fuzzy skin is on or painted. Support interface on a support layer is hard too.
- **Soft:** the area covered by the support toolpaths of each support layer, including raft layers, read from `support_fills` so every support generator is handled the same way. Support lines leave gaps, so the coverage is closed by half the widest support spacing (base, top and bottom interface), which turns stripes into the area the support occupies without growing its outer boundary. Organic-support discs, support brims and first-layer support expansion are part of these toolpaths.
- **Brim:** the body brim produced by `make_brim` for this object alone. Auto brim width, brim ears and painted ears are therefore real, not estimated. On the plate, Orca clips brims to the bed, against other objects’ bodies and supports, and against each other. All of that only removes brim, so the brim of an object on its own contains the brim that will print, given the plate’s brim flow (V3). Support brims (the tree-support brim and the raft’s first-layer expansion) are part of Orca’s support geometry, not of `make_brim`’s output, so they land in `soft` with the rest of the support.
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

Every outline is grown by half the arrange spacing, so two parts placed edge to edge end up a full spacing apart. The Z clearance is applied in the collision test (section 6.3), not baked into bands. A spacing of 0 means “auto” in Orca, which today picks a margin by support type (section 2.1). Items with a profile don’t need that margin, so “auto” gives them 1 mm each, the margin Orca uses for parts without supports.

#### Cache key

A profile is reused only when all of these match:

- Object ID and mesh/volume revision.
- Object transform without XY translation (rotation, scale, mirror, Z offset).
- A hash of the resolved config the footprint print used: layer height, variable layer height profile, support, raft and brim settings, per-object overrides, geometry-relevant per-plate settings, XY shrinkage compensation, the plate’s brim flow and, for a “Default” support filament, the plate’s extruder set.

Instances of the same object share one profile, each with its own XY offset. Instances with different Z rotations get separate profiles.

`content_hash` is computed from mesh data and settings, not runtime IDs, so it’s the same after a project is saved and reopened.

### 6.3 Collision model

Parts A and B, at offsets `tA` and `tB`, collide if a band `a` of A and a band `b` of B are within the Z clearance `c` of each other in height (`a.z_lo < b.z_hi + c` and `b.z_lo < a.z_hi + c`) and any of the following is true:

| Pair | Collides? |
| --- | --- |
| hard vs hard | Always |
| hard vs soft | Always |
| brim vs hard or soft | Always |
| brim vs brim | Never. Orca already resolves overlapping brims: the earlier object keeps the overlap, or touching brims are combined (V3). |
| soft vs soft | Unless merging is allowed for the pair of bands (section 6.7, “Effect on arrange”): the same merge signature, both bands above their raft, and every pair of their support layers that overlap in height is the same layer. Bands apart in height have no such pair, so their soft outlines may overlap: one support column then stands on the other. |

Bands are compared by height range, not layer index, so parts with different layer heights compare correctly.

Orca also clips each brim against other objects’ bodies and supports, so a brim overlapping them wouldn’t cause a G-code conflict either. Treating those overlaps as collisions is a quality choice: it keeps each brim whole.

#### Z clearance

`c = max(arrange_z_clearance, 2 × max(A.max_layer_height, B.max_layer_height))`, with `arrange_z_clearance` defaulting to 1.0 mm. Without a clearance, a short part’s top and an overhang one layer above it would fuse. At about the support top Z distance they bond weakly and mark the surface, and drooping overhang perimeters can sag a few tenths of a millimeter. Fixture 2’s physical print validates the default.

#### Evaluation order

1. **Bounding boxes.** If they don’t overlap, stop.
2. **Shadows.** Test the two shadows. Most candidate positions end here.
3. **Bands.** Walk both band lists with a two-pointer sweep over height ranges extended by `c`, and test outlines per the table above.

#### Independent check before applying

After the nester returns a layout, `footprint::layout_collisions()` (`FootprintArrange/FootprintArrange.cpp`) re-checks every moved item against the other moved items and the fixed ones on its bed. It uses the same profiles, and the nester’s own rule for which pairs may collide (`arrangement::items_may_collide()`), but separate code: plain Clipper intersections, not backend A’s no-fit polygons or backend B’s collision engine. Outlines are grown by each item’s inflation with round joins, which stays inside the square-joined growth libnest2d uses, so a correct layout never fails the check; touching outlines don’t count.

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
    bool                     fixed = false;        // keep-out zones, prime tower, other parts in Fill Bed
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
    std::vector<NestItem>   items;       // items to place, plus fixed items
    std::vector<NestPlate>  plates;      // available plates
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

- **M1.** Merging isn’t available yet, so hard and soft outlines collide with everything. Each item is therefore a single convex polygon: the hull of the profile’s shadow, first-layer soft outline and brim. It replaces the hull built in `get_instance_arrange_poly` (`ModelArrange.cpp`), which ArrangeJob, Fill Bed and the CLI all use, in the same frame: Z rotation removed, relative to the instance offset. For items with a profile, the support-type margin and the plate-wide tree-support margin in `update_selected_items_inflation` (`Arrange.cpp`) are replaced by half the arrange spacing (section 6.2). libnest2d itself is unchanged.
- **M2.** Banded no-fit polygons. The hook goes in libnest2d’s `calcnfp` (`deps_src/libnest2d/include/libnest2d/placers/nfpplacer.hpp`). It already sees both items, already has a per-pair filter (`should_check_collision`), and items already carry their height range. Two other uses of no-fit polygons stay on each item’s full-height hull, which is conservative: the final alignment, which moves the whole pile against fixed items, and the overfit penalty for round beds. The banded no-fit polygon of a pair is:

```text
NFP(A, B) = union over band pairs (a, b) within c of each other in height of:
              NFP(hard_hull(a), hard_hull(b))
              NFP(hard_hull(a), soft_hull(b))  and the reverse
              NFP(soft_hull(a), soft_hull(b))  only where the merge table says the pair collides
```

Each term is a Minkowski sum of two convex polygons, which libnest2d already computes. The placer already unions the no-fit polygons of all placed items, so the change stays inside the NFP calculation. Fixed items (keep-out zones, the prime tower, and the other parts in Fill Bed) enter as already-placed items. Orca’s keep-out volumes with height ranges map naturally onto bands. Backend A folds the brim into band 0’s hard hull, so it never uses the brim-vs-brim relaxation; that only makes it more conservative than the validator.

As built: until M4 adds merging, hard, soft and brim all collide, so each band is one hull of everything it prints. The up-to-32 profile bands are merged into at most six nesting bands (`footprint::nesting_bands()`), each time joining the neighbors whose merged hull grows least, which bounds a pair’s no-fit polygons at 36 small convex ones. `_Item` (`nester.hpp`) carries the bands and the item’s clearance, inflates them like its shape and caches them; each band-pair no-fit polygon is placed for the orbiting band’s top-right vertex and then shifted to the item’s own reference vertex. An item without bands, such as a keep-out zone, still collides with a banded item by its whole shape.

Limit: each band is still a convex hull, so this backend can’t nest into concavities.

#### Backend B as built: the raster nester (M3)

`footprint::raster_arrange()` (`FootprintArrange/RasterNester.{hpp,cpp}`) is the kernel and search of Bambu Studio #13037. Its interface is reworked for footprint profiles, and it adds height slabs and support merge classes. `ArrangeJob` uses it whenever it arranges by footprints and "Nest into concave parts" is on, which is the default.

- **Inputs.** Each item brings its profile through the same `FootprintOf` lookup the independent check uses.
  - With bands (`LayerAware`), each band brings its real hard outline and brim, and its soft outline.
  - Without bands, the item brings the profile's shadow.
  - Items without a footprint use their `poly`.
  - Holes are kept, so parts nest in holes and concavities.
- **Grid.** The grid has 960 cells along the bed's longer side at Medium effort, or 640 when rotation is on: rotation multiplies the rasters per part and is otherwise too slow (14–20 s at 960 in the benchmark). Low and High effort scale both (`raster_options()`). Every outline is grown by its item's inflation plus half a cell diagonal and rasterized conservatively. Placed outlines therefore never come closer than the two inflations, which is exactly what the independent check tests. The pull request's trick of letting automatic spacing absorb half a cell is dropped, because the check would flag it.
- **Height slabs.** Bands reach up by the clearance and are cut into at most 4 slabs at band edges. Adjacent slabs merge where that makes the fewest bands, weighted by area, cover more height, which can only add collisions. Two bands share a slab exactly when they are within the clearance.
- **Merge classes.** Items with the same merge signature and identical support layers form a class; at most 3 classes with two or more members get grids. Each slab has an "any" grid and one "blocked for class m" grid per class. A hard outline tests "any" and is stamped into all of the slab's grids. A soft outline of class m tests "blocked for m" and is stamped into the rest. Identical support layers imply `support_layers_match()`, so the check accepts every overlap this allows.
- **Search.** The search is as in the pull request: greedy plate by plate, with item orders × gravities run in parallel on TBB and the most placed area winning per plate. It then tries tall-first and any-angle passes, and aligns the pile. A fixed seed makes it deterministic; a unit test checks that two runs give identical layouts.
- **Plate rules.** Orca's two hard rules carry over: compatible filament temperatures, and nesting extruder sets when multi-materials per plate are off. Plates needing the compacted prime tower's rod clearance, and non-polygon beds, use libnest2d (backend A). Rescue rotations, for parts that fit only diagonally, are tried only when rotation is on; the pull request tried them even with rotation off.
- **Fallback.** A raster layout that fails the independent check is logged as a bug. The arrange falls back to backend A on the same footprints, then to hulls.
- **Benchmark.** Without rotation, backend B is as dense as the pull request's nester or denser on every scenario, for example 4.478 plates instead of 4.559 on the 81 printer parts, in 0.7–1.2 s.
- **Tests.** `tests/libslic3r/test_raster_nester.cpp` covers nesting in a hole, filling a concavity, spacing and determinism, tucking under an overhang only with bands, and overlapping support bases only where they merge. Each test also runs the independent check.
- **In the app.** Checked end to end through the MCP harness on 6 December 2026. No arrange fell back, and no slice reported a G-code conflict.
  - A mushroom with four short cubes: all four stand under the cap (backend A fitted three), with 4 slabs, in 0.13 s.
  - Two supported mushrooms without interfaces, with support grown 3 mm: 46.5 mm apart with merging off, and 39.5 mm apart with merging on (1 merge class). With merging on, the slice merges their bases and uses less filament, 17.97 g against 18.13 g.

#### Backend B candidate: jagua-rs/sparrow (not chosen)

> The engine for this backend is chosen by a benchmark at the start of M3 (“Choosing the engine”, below). The design here is one candidate. Code from other candidates gets a code-quality review before it’s used.

- **Packaging.** A Rust static library under `src/rust/footprint_nester/`, built through Corrosion (CMake integration for Cargo) and exposed through a small C ABI with a cbindgen-generated header. Polygons cross the boundary as flat arrays of millimeter coordinates.
- **Composite items.** As far as we know, jagua-rs handles one simple polygon per item (V6). The crate extends its collision engine with composite items: an item is a set of simple polygons that move rigidly together, each tagged with a height range and a class (hard, soft or brim). That one mechanism covers bands, outlines with several islands, and polygons with holes, which are split into simple pieces before crossing the C ABI. Collisions between shapes follow section 6.3, with soft-vs-soft decided by the merge table. This patches jagua-rs, so the crate vendors a patched copy, and the extension is offered upstream. This is the largest technical risk, so M3 starts with a spike that validates composite items, including performance with many shapes per item.
- **Fixed bed.** sparrow is built for strip packing, where it repeatedly solves “do these items fit in this container?” and shrinks the container. A plate is already a fixed container, so the fork runs that feasibility search directly against the bed. For a compact layout, it then shrinks a virtual region inside the bed (centered, or anchored to a corner per the alignment setting) until the effort budget runs out.
- **Multiple plates.** Overflowing parts move to the next plate, and a new plate is created if needed. Orca’s plate rules (section 6.5) are penalties that depend on placement order, so backend B must reproduce them inside its search, not by splitting parts into groups beforehand; how is an open question (section 12.3). Confirm what bin-packing support jagua-rs exposes before designing this in detail (V6).
- **Determinism.** The search budget is an iteration count (`effort`). The number of worker threads is fixed regardless of core count, and worker results are combined at fixed iteration boundaries, with ties broken by worker index. The seed is derived from the sorted content hashes of the items and the positions of fixed items, never from runtime `ObjectID`s, which change when a project is reopened. So the same build given the same input gives the same layout (G7). A wall-clock cap (default 30 s) returns the best layout found so far; a result cut short by the cap or by cancelling is marked non-deterministic in the log. Determinism matters for pressing Arrange twice, CI assertions and bug reports. Undo restores saved positions and doesn’t depend on it.
- **Effort.** The UI offers Low, Medium and High, mapped to iteration budgets calibrated so that Medium finishes in about 3 seconds for 50 parts on a reference machine. Slower machines take longer at the same level. The search keeps the best valid layout so far, shows it as progress, and returns it if cancelled.
- **Rotation.** Translation-only by default. If rotation is enabled (Orca tries a start angle per item, then steps of 45°), the nester uses cached bands rotated geometrically and grown by a small tolerance, because rotating by arbitrary angles in integer coordinates isn’t exact. Backend A does the same with rotated hulls. The real geometry can still differ, because slicing and grid-aligned support patterns aren’t rotation-invariant. So before the layout is checked, every item placed at a new rotation is re-sliced at that rotation in a footprint print, and its profile is refreshed and cached under that rotation. Collisions involving those items are expected, not bugs. Backend A (M1) then arranges the whole layout again without rotation, which uses only exact profiles and so always passes; re-placing just the rotated items with everything else fixed is a later refinement. The layout is applied only after it passes the independent check.

#### Backend decision

| Option | Concave parts | Speed | Effort | Decision |
| --- | --- | --- | --- | --- |
| A: libnest2d, banded hulls | No | Fast | Low | Default through M2. Remains the fallback when the Rust backend is disabled or fails the check. |
| B: jagua-rs/sparrow | Yes | Seconds, by effort level | High | Candidate in the M3 benchmark. |
| C: Raster grid with collision search | Yes, to grid resolution | Fast | Medium | Candidate in the M3 benchmark. Rasters handle islands and holes with no extra work. Bambu Studio #13037 implements one (section 2.4). |
| D: Exact integer programming | Yes | Small instances only | High | Rejected for interactive use. |
| E: Portfolio of B and C, keeping the best result | Yes | Same wall-clock time, more CPU | Medium on top of B and C | Candidate in the M3 benchmark. |

#### Choosing the engine

The goal is the best packing, so M3 starts by measuring candidates instead of committing to one:

- **Candidates:** backend A as the baseline; sparrow on jagua-rs, as in Bambu Studio #12119 or used directly from its upstream crates; the raster nester from Bambu Studio #13037; and option E, which runs several engines in parallel and keeps the best result.
- **Inputs:** the fixture scenes plus a set of real multi-plate projects. Every candidate gets the same profile shadows, so supports, brims and rafts count the same way for all of them.
- **Measures, in priority order:** plates used and parts left unplaced; then bed area used on the fullest plates; then time to the first valid layout and to the final one at each effort level. Determinism, memory, and how much work height bands and hard/soft classes would take in each engine break ties.
- **Decision:** the winner gets height bands, the effort budget and determinism (this section). Code taken from any candidate gets a code-quality review first (section 2.4).

#### Benchmark results (M3)

Run on 6 December 2026 with `sandboxes/arrange_benchmark` (README there). Every engine got the same outlines, and one exact check scored every layout.

**Inputs.** Outlines are from libnest2d's test data:

- the 27 printer parts;
- the same parts three times (81);
- 27 concave "stegosaur" parts;
- 32 parts with holes;
- 60 generated L, U and C shapes.

Beds were 220, 256 or 180 mm square, with 2 mm spacing.

**Score.** "Plates" counts the plates used, with the last plate counted by how full it is; lower is better. The check allows each part's spacing to be 0.1 mm short. Every engine came in under 0.1 mm² of overlap at that tolerance. Engine A's layouts with rotation are the exception: they show real overlaps, which still need looking into.

**Results.**

| Scenario | A: libnest2d hulls | C: raster, default grid | C: raster, 1280 cells | B: sparrow, 2 s/plate | B: sparrow, 10 s/plate |
| --- | --- | --- | --- | --- | --- |
| Printer parts, 27 | 2.426 (0.1 s) | 2.126 (0.3 s) | **2.098** (2.5 s) | 2.313 (4.6 s) | 2.175 (14 s) |
| Printer parts ×3, 81 | 4.656 (0.3 s) | 4.559 (0.2 s) | **4.472** (2.4 s) | 4.600 (9.4 s) | 4.628 (23 s) |
| Stegosaur, 27 | 2.534 (0.1 s) | 2.277 (0.4 s) | **2.275** (2.7 s) | 2.284 (5.1 s) | 2.277 (21 s) |
| Parts with holes, 32 | 2.240 (0.0 s) | 2.062 (0.3 s) | 2.062 (1.9 s) | 2.036 (3.9 s) | **2.025** (9.1 s) |
| L/U/C shapes, 60 | 3.205 (0.0 s) | 2.369 (0.3 s) | **2.340** (1.6 s) | 2.348 (4.8 s) | **2.340** (19 s) |
| Stegosaur, rotating | 2.495 (0.5 s) | 2.209 (4.6 s) | 2.201 (30 s) | 2.171 (5.1 s) | **2.142** (21 s) |
| L/U/C, rotating | 3.244 (0.2 s) | 2.312 (5.8 s) | **2.275** (34 s) | 2.342 (4.8 s) | 2.298 (21 s) |
| Printer parts ×3, rotating | 4.652 (1.5 s) | 4.473 (2.9 s) | 4.392 (46 s) | **4.360** (11 s) | 4.409 (30 s) |

**What the results show.**

- Convex hulls (A) are worst everywhere. On the L/U/C set they need a fourth plate.
- Without rotation, which is Orca's default, the raster nester at 1280 cells is the densest or tied on four of five sets, in about 2 s. sparrow wins on the parts with holes by 0.04 plates, at four to five times the time.
- With rotation, sparrow is 0.03–0.06 plates denser on two of three sets. The raster nester tries only quarter turns until other angles would save a plate. Finer angles, or keeping other angles whenever they fill plates better, made no difference, and a finer grid costs 30–46 s.
- sparrow's results depend on the wall clock, so they're not deterministic: 10 s per plate was sometimes worse than 2 s. The raster nester is deterministic.

**Decision.** Backend B is the raster nester (option C).

- Its effort budget is the grid's cell count: 640 at Low, 1280 at Medium.
- It gets height bands as slabs at band boundaries, and hard and soft classes as separate grids (section 6.4, backend B as built).
- Code-quality review findings (section 2.4) that shape the port:
  - only the kernel (`RasterArrange.{hpp,cpp}`) is taken, not the pull request's support estimate, support slicing, cache, legacy-path change or GUI and CLI wiring;
  - its interface is reworked for footprint profiles and the rotation frame is fixed;
  - its tests are ported to Catch2 v3 in the existing suites.
- sparrow (option B) stays a candidate for a later "maximum effort with rotation" mode, or in a portfolio with the raster nester (option E). That needs composite items, meaning several shapes per item with classes and height ranges, in both jagua-rs and sparrow. It also needs iteration budgets for determinism and Rust in the build. The pull request's crate is pinned to jagua-rs 0.8, so a port would start from the upstream sparrow and jagua-rs 1.x crates.

### 6.5 Bed and fixed items

- **Printable area.** Every band must lie inside the bed shape.
- **Skirt.** As today, the bed is shrunk by the skirt distance plus the skirt’s loops times the first-layer line width.
- **Keep-out zones.** Orca already models these as fixed virtual items (`PartPlate.cpp`): bed exclusion areas, per-nozzle exclusion volumes with height ranges, the wrapping-detection area, the extrusion-calibration strip on supported printers, IDEX zones and belt strips. Volumes with a height range collide only with bands whose heights overlap it; the others apply at every height.
- **Prime tower.** A fixed item, never moved by arrange, with one full-height hard band. Its outline comes from Orca’s existing estimate, which includes the tower’s brim and cone. Whether the real tower can exceed that estimate is still open (V12); until it’s resolved, the outline gets a margin.
- **Plate rules.** Orca decides which parts may share a plate with penalties during plate selection, which depend on placement order. Filament temperature classes must be compatible, and with “Allow multiple materials on same plate” off, extruder sets must nest. Bed temperature is only a sort key. Backend A keeps these rules unchanged; backend B must reproduce them (section 6.4).
- **Scope of an arrange.** As today: “Arrange all” covers every unlocked plate, and arranging one plate leaves parts on other plates out. Arrange ignores the selection, so the only real parts that act as fixed items are the other parts on the plate in Fill Bed. They need profiles too; using their legacy hulls would let copies land in their supports. Arranging a selection while unselected parts stay fixed would be new behavior, deferred to future work.

#### Fill Bed as built (M5)

`FillBedJob` uses the same arrange settings as Arrange, and footprints work the same way:

- **Profiles.** The part being copied and the other parts on its plate request footprints with the plate's config. The others are fixed items, and every copy shares its original's footprint.
- **Placing.** With concave nesting on, `footprint::fill_bed()` (`FootprintArrange/FootprintFill.{hpp,cpp}`) places the part's instances and as many copies as fit, up to 500. It decides the count itself; the estimate from the hull only sizes the fallback. Instances that print otherwise than the part, turned for one, can't share its lattice, and the raster nester places them and the copies instead. With concave nesting off, or when the prime tower rule needs it, libnest2d places copies on footprint hulls, as many as the footprint's area allows. Only the first plate is filled, as before.
- **Fallback.** The layout is checked independently, counting the copies on the plate. If the check fails, or the part has no footprint, the fill runs again by hulls: by the grid of empty cells above 100 items, as upstream does, and by libnest2d otherwise.

`fill_bed()` packs copies in lattices, since copies of one part tile best in a repeating pattern:

1. **Shapes.** A copy's outlines per height slab are split by what they may overlap: support base that the merge pass prints once may overlap other support base, brims that print as one may overlap each other, and nothing else may overlap anything. Outlines are coarsened by 0.05 mm, and round offsets use a 0.005 mm arc tolerance. Clipper's default would be 3 nm, which gives thousands of vertices per arc.
2. **No-fit regions.** For each pair of orientations, the region where one copy's origin must not be relative to another's: the Minkowski sum of one copy's hard outlines with the reflection of all of the other's, and of soft with brim, both ways round, per slab. Sums of large polygons run in parallel blocks. Orientations are the quarter turns, only with rotations allowed, turned exactly in integers; a turn whose region matches another's within 1% is dropped.
3. **Lattices.** For one orientation, short vectors on the no-fit region's boundary are tried as lattice bases: up to 400 lattices, the densest and the axis-aligned ones. Pair lattices put a copy turned half way round between each pair, at up to 16 offsets that minimize the pair's hull area. With rotations, every pattern is also tried turned a quarter.
4. **Counting.** Each pattern is counted on the bed, inside it and clear of fixed items, at its corner alignments and a 4 by 4 grid of offsets. The 48 that hold the most, and the 16 whose leftover strips promise most, are counted again at offsets touching the bed and fixed items, and at a 16 by 16 grid. Offsets a lattice vector apart place the same copies, so only one of them is counted. Counting stops at the number of copies wanted, and a pattern holding more keeps its lowest copies. Without that, a small part beside fixed items would cost time growing with the square of the copies that fit.
5. **Gaps.** Each shortlisted fill is completed copy by copy, in rows 0.5 mm apart at the leftmost free x, with every orientation in use. Copies placed one by one from an empty bed compete too. The most copies win; of as many, a lattice.

The packing study (`sandboxes/packing_study/README.md`) fills a 256 mm bed with copies of 20 random parts, half of them supported. Filling by the raster nester placed 2229 copies in 46 s, or 2337 in 179 s with rotations. `fill_bed()` places 2524 in 0.1 s, or 2563 in 0.3 s with rotations. Every layout passes `layout_collisions()` and slices without a G-code conflict.

In the app, before the lattice fill, filling a plate with the supported mushroom of the end-to-end test placed 25 copies with merging off and 36 with it on (69 offered, 4.4 s). Both plates sliced without a G-code conflict.

### 6.6 Applying results

- Translations and rotations are applied to `ModelInstance` offsets on the UI thread in `ArrangeJob::finalize`. The undo snapshot named “Arrange” is taken by `Plater::arrange()` before the job starts, as today.
- For objects that only moved, `Print::apply` keeps slices, perimeters and infill. Supports re-run for tree and organic supports whose first instance moved, and for every support type when bed exclusion volumes are configured (section 2.3). Skirt/brim, prime tower, support merge and G-code always re-run.
- Rotated objects re-slice in the plate’s `Print` as usual. Their footprint profiles were already refreshed and checked before applying (section 6.4).

### 6.7 Cross-object support merging

#### Where it runs

A new print-level step, `psSupportMerge`, runs after every object has finished `posSupportMaterial` and before G-code export. It reads each instance’s support base islands in world coordinates and produces shared support regions owned by the `Print`, not by any one `PrintObject`. Instances of the same object take part too, since their supports conflict the same way.

The brim step needs no change. Support brims are part of the support geometry, so they merge along with the base they belong to, and body brims are already clipped against every object’s supports (V3).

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

**Support layers follow the object layers (as built).** Orca turns `independent_support_layer_height` on by default. Each object then spaces its support layers on its own: a 20 mm and a 27 mm part on a 0.2 mm print got support layers about 0.3 mm thick, at different heights. Their support layers never coincided, so merging only ever worked between copies of one object. With `support_merge_across_objects` on, `normalize_fdm_2()` now turns `independent_support_layer_height` off, as a printed prime tower does. Support layers then follow the object layers, and different parts with the same layer heights merge on every support layer. `Print::apply` re-slices the objects when the normalized value changes, and the settings tab greys the option out while merging is on. The cost is support printed at the object layer height rather than in thicker layers. The footprint print uses the same normalized config, so footprints have the merged layering.

Test: a 20 mm and a 27 mm mushroom side by side share support regions on more than 50 layers (98 in the test scene); before the change they shared none.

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

As built (M4b): the predicate is `arrangement::support_layers_match()` (`Arrange.cpp`) plus a signature and raft check, and the nester and the independent check both call it.

- **Rule.** Two bands' soft outlines may overlap when the items have the same merge signature, not 0; both bands start at or above their item's raft top (`merge_floor`); and every pair of their support layers that overlap in height is the same layer. The merge pass merges islands on layers with exactly equal bottoms and tops, so it prints any overlap this allows once. A per-band key was tried first and dropped: keys never match between different bands of two parts, such as one part's first-layer band and the other's next band, and those pairs are within the clearance, so no overlap was ever allowed.
- **Signature.** The footprint print records `support_merge_signature()`, whether the part flushes into support, and its raft top in the profile. Arrange uses the signature only when `support_merge_across_objects` is on, and not for parts that flush into support when the project has several filaments. That is stricter than the print, which counts the filaments a plate actually uses, so arrange never allows an overlap the print won't merge. The setting doesn't change a footprint, so it isn't part of the profile's config key.
- **Nester.** With a signature, each nesting band also carries the hulls of its hard outline and brim, and of its soft outline. For a pair of bands that may merge, `bandedNfps` keeps apart only hard–hard, hard–soft and soft–hard; otherwise the whole hulls, as before. `_Item` carries the signature, the raft top, the support layers and a pointer to the rule, so libnest2d stays independent of libslic3r.
- **Independent check.** `layout_collisions()` takes the same `LayerAware` and applies the rule to the profile's own bands, with exact outlines. The rule holding for two nesting bands implies it holds for the profile bands inside them, so a layout the nester finds never fails the check.
- **Result.** In the end-to-end test, two mushrooms without support interfaces whose base is grown 3 mm past the cap stand with their centres 39.4 mm apart instead of 46.4 mm. Slicing them there merges their bases and reports no conflict. With interfaces, expansion widens the interfaces too, and those are hard, so mushrooms gain little. Organic trees, whose trunks flare at the bed below interfaces that stay apart, are where merging should help most. That still needs a fixture (fixture 1).

#### Growing trees across parts (measured, not built)

Merging prints overlapping support bases once. It doesn't grow one tree system for several parts, so trees from different parts never share trunks. Orca grows organic trees one object at a time, and one object's support is shared by all its copies. Growing trees across parts would therefore need support per instance, and a tree generator that sees every part on the plate. It would also feed back into arrange, which places parts by footprints sliced alone.

To see whether that is worth building, two scenes were sliced on 7 December 2026, with organic tree support and no brim. Each was sliced as separate objects, and as one object, where Orca grows the trees together:

| Scene | Separate objects | One object (joint trees) |
| --- | --- | --- |
| Two T-shaped parts, arms pointing at each other 4 or 12 mm apart | 4.27 g, 0.98 g of it support, 16 min 39 s | 4.29 g, 0.99 g support, 16 min 36 s |
| Four 35 mm parts in a ring, ledges reaching toward a shared centre | 8.54 g, 1.67 g support, 35 min 11 s | 8.30 g, 1.44 g support, 34 min 32 s |

Joint trees saved nothing for the arms, and about 3% of the material and 2% of the time in the ring, which was built to favour shared trunks. That is too little for a change of this size, so it isn't planned. Where it matters, parts can be assembled into one object, and Orca then grows their trees together, though arrange then moves them as one unit.

#### Preview

v1 prints shared regions with the normal support role, so the preview and its legend don’t change. A separate “Shared support” legend entry can come later.

#### As built (M4)

The printing side is in `Support/SupportMerge.{hpp,cpp}`, with hooks in `Print`, `GCode` and `ConflictChecker`; arrange's side is under “Effect on arrange” below. It differs from the plan above in these ways:

- **Suppression is exact.** Each shared region lists, per instance, the support extrusions it replaces, as sorted pointers into the support layer. G-code export and the conflict checker skip exactly those. There is no point test and no clipping fallback.
- **Islands.** An island is the closing of the coverage of an object’s *plain* base extrusions (role `erSupportMaterial` at the layer’s own height) on a layer. Each extrusion is assigned to the island holding a point strictly inside its coverage. An open path’s end lies on the edge of its butt-capped coverage, so the end isn’t used. Each extrusion’s coverage is unioned on its own before it meets others: a closed path’s coverage can come out clockwise and would cancel its neighbours in a non-zero union. The footprint extraction had the same latent bug and now uses the same helper (`footprint::append_coverage`).
- **No support goes missing.** The refill area is the union of a cluster’s islands minus everything else its instances print on that layer (interfaces, transitions, ironing, base lowered under unsynchronised contacts), each closed the same way. An extrusion is replaced only if the refill area, grown by 0.1 mm, covers it. An extrusion that isn’t covered is kept, and the refill keeps off it, repeating until stable.
- **Refill.** The refill copies `generate_support_toolpaths()` for the cluster’s first island’s object: the base flange on the first layer, organic `tree_supports_generate_paths` with the default pattern, otherwise the base pattern with its angle alternation, density and flow. It is aligned to that object’s own grid, so it stacks on the object’s support above and below. The signature makes the other objects’ settings equal, so “use the denser setting” isn’t needed.
- **Eligibility.** The signature covers support filament, interface filament, style, base pattern, fill pattern, wall count, angle, density and line width. It is 0, so no merging, for: no support; flush into support on a print with several filaments; belt printers; a base interface under a soluble interface; and the Tree Slim, Strong and Hybrid styles, which draw their own toolpaths. Normal (grid, snug) and organic supports merge. Raft layers never merge. Nothing merges when printing by object.
- **Position in the layer (V11).** Shared regions print in the extruder pass that prints the base of the region’s settings object, after first-layer brims and before the instances. A region prints only if that pass exists and every instance it replaces support of prints its base with the same extruder at that layer. Otherwise those instances print their own base. That fallback covers mixed-filament slots and any difference in how “Default” resolves.
- **Labels (V8).** Shared regions are emitted before any instance of the pass sets its start label. Pending end labels are flushed by the first travel, and unused start labels are cleared. So shared support is outside every label mode by construction. With comment labels, it is marked `; printing shared support`.
- **Conflict checker.** Each instance’s support layers drop the replaced extrusions and gain the regions that print at its origin, owned by that instance.
- **Invalidation.** `psSupportMerge` follows `psSkirtBrim` and is now `psSlicingFinished`. It is invalidated by any object step, by instances moving, by objects being added or removed, and by changes to `support_merge_across_objects` or `print_sequence`.

Tests (`tests/fff_print/test_support_merge.cpp`): two copies of a mushroom whose supports overlap. Every replaced extrusion is plain base inside its region; less support is extruded; shared support is outside object labels; off by default, not by object, not with Tree Hybrid. The test scene still reports a conflict at the top, where the two copies’ support *interfaces* overlap. Interfaces never merge, so that conflict is real. Arrange keeps interfaces apart, since they are hard outlines.

### 6.8 Verification and repair

- **Before applying.** The independent check in section 6.3, after rotated and re-plated items have been re-sliced (section 6.4), is the main safeguard.
- **After slicing.** Orca’s existing G-code conflict check runs as usual, with the suppression rules from section 6.7. A conflict between arranged parts here means a profile didn’t match what printed, most likely a config mismatch in a footprint print (section 6.1) or a brim difference (V3). The pair’s profiles are logged for diagnosis, and a notification lists the pairs and offers a “Re-arrange to fix” action. That action re-places the conflicting parts with all other parts fixed, adding extra spacing for those pairs (doubling from 1 mm, at most three times).

As built (M5):

- **Notification.** When the G-code conflict check reports two parts, as opposed to a part and the wipe tower, the Preview shows a second notification beside Orca's serious warning: "Arrange can move just these two parts apart, keeping the rest of the plate as it is." Its link, "Re-arrange to fix", calls `Plater::rearrange_to_fix()`. The conflict is logged with both instances' ids.
- **Fix mode.** `Plater::rearrange_to_fix()` starts `ArrangeJob` in fix mode (`ArrangeJob::FixRequest`):
  - It selects the plate of the first conflicting instance; a locked plate is left alone.
  - The two instances are the moving items. Every other part on the plate is fixed, along with the plate's wipe tower and exclusion areas, and other plates are locked.
  - Everything else works as in a normal arrange: footprints, backend B and the check.
- **Spacing.** The moving parts keep extra spacing: 1 mm on the first fix of a pair, then 2 mm, then 4 mm. After three tries the link isn't offered again. Tries are counted per pair of instance ids for the session.
- **Profiles.** The pair's footprint profiles aren't dumped yet; the log has the conflict and the instances.
- **Checked** end to end through the MCP harness: two overlapping cubes slice with the conflict warning and the "Re-arrange to fix" notification. The harness can't click a notification's link, so the fix itself was checked by reading the code: it reuses the single-plate arrange's frame conversion and `finalize`.

### 6.9 UI

**Arrange settings popup:**

- “Use sliced footprints (supports, brim, raft)”. On by default. Applies to explicit arranges: the Arrange button, A and Shift+A, the plate menu and icon, and the CLI flag. Automatic arranges (cloning with the auto-arrange preference on, and adding a sample model) slice nothing: parts whose profile is already cached use it, the rest keep their hull. Arrange handles a mix of both, since items with a footprint simply get no support margin. Copies made by cloning share their original’s profile, so after one explicit arrange they are cached. Import and paste don’t arrange; they place parts with a grid search, which is unchanged.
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


**Footprint overlay (as built, M5).** "Show footprints on the bed" in the arrange popup (app config `arrange/show_footprints`, off by default) draws each part's footprint in the Prepare view: the support base that may merge in amber, and bodies, interfaces and brims in blue, from the profile's bands.

- **Which footprint.** `FootprintRequests::request()` records, per instance, the cache key it asked for and its `footprint::object_key()` (`GUI::instance_footprints()`). The overlay draws an instance only while that key is still the instance's own and the cache holds the profile, which covers geometry and rotation changes. Changed settings are caught at the next arrange or background slice.
- **When it rebuilds.** The overlay rebuilds its two models only when an instance, its footprint or its position changes.
- **Checked** in the app with two supported mushrooms after Arrange: the support base's amber reaches 3 mm past the caps, as `support_expansion` grows it.

### 6.10 New configuration keys

| Key | Scope | Type | Default | Notes |
| --- | --- | --- | --- | --- |
| `use_sliced_footprints` | App (`arrange`) | bool | `true` | Use sliced footprints for explicit arranges (section 6.9). |
| `parts_under_overhangs` | App (`arrange`) | bool | `true` | Use height bands; off means one outline at all heights. |
| `overhang_clearance` (app config, `arrange`) | Arrange popup | mm | `1.0` | “Clearance under overhangs”. Floored at 0.2 mm, and per pair at twice the larger layer height (section 6.3). The default still awaits the physical test of fixture 2. |
| `nesting_effort` (app config, `arrange`) | Arrange popup | 0–2 | `1` | “Nesting effort”: Low, Medium, High. Backend B's grid and slabs (`footprint::raster_options()`): 640, 960 or 1280 cells (480, 640 or 960 with rotation) and 2, 4 or 6 slabs. |
| `concave_nesting` (app config, `arrange`) | Arrange popup | bool | `true` | “Nest into concave parts”: backend B, or backend A on footprint hulls. |
| `arrange_engine` | App | enum `hulls`, `concave` | `hulls` until M3 is stable |  |
| `arrange_effort` | App | enum `low`, `medium`, `high` | `medium` | Concave engine only. Iteration budget. |
| `arrange_band_tolerance` | App | percent | `10` | `tau` in band compression. |
| `arrange_max_bands` | App | int | `32` |  |
| `arrange_background_profiles` | App | bool | `false` | Build profiles while idle (section 6.1). |
| `support_merge_across_objects` | Print (process) | bool | `false` | Changes G-code. Saved in 3MF. Also read by arrange, through `can_merge_soft`. |

Arrange settings live in app config, in the existing `arrange` section next to `min_object_distance_*` and `enable_rotation_*`, because they only change positions. Merging is a print setting because it changes G-code and has to travel with the project. Arrange reads it too, because it decides which supports may overlap.

---

## 7. Performance targets

These are starting targets to measure against, not measurements.

| Stage | Target |
| --- | --- |
| Footprint print (slicing, perimeters, prepare-infill, supports, brim) | No slower than the same steps in a normal slice; reported per object |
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
- Support brims (tree-support brim, raft first-layer expansion) merge along with their support base, and no body brim is printed inside a merged region.
- Determinism: the same input arranged twice at a fixed effort gives the same layout, and the seed is unchanged after the project is saved and reopened.
- `LayoutValidator` catches deliberately injected faults, such as an offset or orientation error at the C ABI.
- Labels: in each label mode, parse the G-code and check that no shared-region line falls inside an object label block.
- A1′: a part’s printed geometry at a bed edge, next to exclusion volumes, and as the plate’s second object (with a different first-object brim flow) is contained in its profile.

### Fixture scenes (3MF)

| # | Scene | Checks |
| --- | --- | --- |
| 1 | Several parts with organic supports, placed close together | First-layer conflicts (G1); merging (G4) |
| 2 | Mushroom-shaped parts with short parts nearby | Tucking under overhangs (G2); Z clearance |
| 3 | L- and U-shaped parts | Concave nesting (G3) |
| 4 | Objects with different layer heights and variable layer height | Height-range comparison; merge predicate |
| 5 | More parts than fit on one plate | Overflow to new plates; plate rules |
| 6 | Multi-material with a prime tower | Fixed items |
| 7 | Brim ears, painted ears and mixed brim types | Footprint-print brim against the printed brim (V3) |
| 8 | Rafts | Soft outlines in the first band |
| 9 | Objects off the plate, across its edge, and overlapping each other | Footprint prints don’t depend on plate state |
| 10 | Same layer height, different support Z distances and independent support layer height | Arrange and the merge pass agree |

### Property test

Generate random parts and settings, arrange, slice, and require that the G-code conflict check reports nothing, apart from parts the nester explicitly listed as unplaced.

As built (M5): `tests/fff_print/test_footprint_property.cpp`. It runs 6 seeds by default; `FOOTPRINT_PROPERTY_SEEDS` and `FOOTPRINT_PROPERTY_FIRST` choose others. Each seed draws:

- **Parts:** 3 to 6, each a box, mushroom, L-block or T with a side arm, in one or two copies.
- **Settings:** support on or off, normal or organic tree support, a raft of 0 or 2 layers, no brim, outer brim or auto brim, 0 or 2 top interface layers, 0 or 2 mm support expansion, merging on or off, and 0.2 or 0.28 mm layers.

Every part is footprinted and arranged by backend B with bands. The layout must pass the independent check, and the first plate's slice must report no G-code conflict. 300 seeds pass, twice in a row. Getting there fixed four bugs:

- **Rafts.** Backend B let rafts of one merge class overlap. Rafts never merge, so soft outlines below the raft top are now hard, and the raft top is part of the merge class key.
- **`Line::overlap` (upstream bug).** It projected segments on X only, so (nearly) vertical collinear lines that only share an X coordinate were reported as overlapping. It now projects on the line's own direction. A regression test is in `test_geometry.cpp`, and the fix can be offered upstream.
- **Touching islands.** Support islands of two copies that only touched end to end overlapped by less than a Clipper intersection keeps, so they printed apart and their lines overlapped by 0.05 mm. Islands closer than 0.1 mm now merge.
- **Refill cascade.** A sheath a fraction of a millimetre outside the refill area, at a rounded island corner, was kept. That cut its band out of the area and uncovered the lines ending on it, which cascaded. Extrusions within 0.5 mm of the area now widen it by their own coverage and are still replaced.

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
| M0: Plumbing | Resolve V5, V9 and V12 (done). Footprint prints, concurrent builds, profile builder and cache. Footprint prints run the whole `Print::process()` on a one-object print, which guarantees the same geometry as a real slice; skipping steps that don’t affect the footprint is an optimization to measure first. The fixture scenes are built in code in `tests/fff_print/test_footprint.cpp`; the footprint overlay moved to M5. | Profiles shown correctly for all fixtures, including fixture 9; first-arrange time measured on the fixtures; no change in arrange behavior; section 12.1 updated. |
| M1: First-layer footprints | Backend A inside the existing pipeline, one convex polygon per item (hull of shadow, first-layer soft outline and brim); support-type margins replaced by the arrange spacing for profiled items; `LayoutValidator` for single-band profiles. | No first-layer conflicts on fixtures 1, 7, 8 and 9; every existing arrange constraint from V2 still holds; every layout passes the independent check (G5). |
| M2: Z bands | Banded no-fit polygons with Z clearance in backend A; `LayoutValidator` extended to bands. | Fixture 2 tucks short parts under overhangs at the configured clearance; density gain over M1 measured for several `tau` values. |
| M3: Concave engine | Benchmark the candidates first (section 6.4, “Choosing the engine”), after a code-quality review of any that come from other pull requests. Then add height bands, the effort budget and determinism to the winner. | Benchmark results recorded; the winner is denser than backend A on fixtures 2 and 3 at Medium effort; deterministic across runs and across save and reopen; passes the independent check. |
| M4: Support merging | Resolve V7, V8 and V11. `psSupportMerge`, shared predicate, per-instance suppression, standalone fill, labels, conflict checker; then arrange lets mergeable support bases overlap (M4b). | Fixtures 1 and 10 print with touching support bases and no conflicts; label tests pass in every mode. |
| M5: Repair and polish | Local re-arrange action, notifications, Fill Bed with footprints, background profiles, footprint overlay in the Prepare view, docs. | Property test passes on a large random set. |

Status on 6 December 2026: M0 to M5 are built and pushed on the `betterarrange` branch. Open:

- the physical prints in section 10, including fixture 2's Z clearance and cancelling an object on each firmware;
- fixture 1, organic supports placed close together, as a 3MF scene;
- a "maximum effort with rotation" mode on sparrow (section 6.4);
- clicking "Re-arrange to fix" from the test harness, which can't click notification links.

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

| ID | Item | When | If false | Status |
| --- | --- | --- | --- | --- |
| V1 | A1′: support and brim geometry don’t depend on XY position or on other objects (except brim clipping), and XY moves keep `posSlice` through `posSupportMaterial` valid, for every support type. | M0 | Profiles built at a canonical position are wrong for that support type: exclude it from footprint mode (legacy shape), and moves on sliced plates are no longer cheap for it. | **Done; partly holds.** Clipping only removes geometry, so profiles built with clipping off are conservative. Exceptions: first object’s brim flow, extruder set (section 2.3). XY moves re-run tree and organic supports, and every support type when exclusion volumes exist. |
| V2 | What current Orca arrange does: brim inflation, plate grouping by bed temperature and filament, calibration keep-out, alignment modes, wipe tower, locked plates, rotation steps, sequential mode. | Before M0 | Update section 2.1 and the M1 scope. | **Done.** Section 2.1 rewritten. |
| V3 | A brim generated for one object alone contains the brim printed on the plate; whether Orca already resolves brim-on-brim overlap; whether Orca generates brim around support bases, and whether that brim can be generated separately from the body brim. | M0 | If not a superset, grow the brim by a margin or fall back to estimating it. If overlap isn’t resolved, brim vs brim keeps colliding (the default). If support brim can’t be separated, the whole brim counts as body brim, which blocks first-layer merging wherever support brims are on. | **Done; holds.** Brim clipping only removes brim, brim overlaps are resolved, and support brims are part of the support. Exception: brim width rounding uses the first object’s brim flow. Auto width doesn’t depend on bed type. |
| V4 | Whether Orca has PrusaSlicer’s newer arrange (`src/libslic3r/Arrange/`, `arr2`), and which directory and namespace names are free. | Before M0 | Rename directories; revise backend A’s integration points. | **Done.** Old arrange only; names free. |
| V5 | Which per-plate settings affect geometry, and how the plate assembles an object’s config, so footprint prints can reuse it. Also whether a `Print` can run outside a `PartPlate`. | M0 | Footprint prints need their own config assembly, with a higher risk of mismatch. | **Done.** Plate keys: `curr_bed_type`, `skirt_start_angle`, first and other layer print sequences, `print_sequence`, `spiral_mode`, and the filament maps. Geometry changes with `spiral_mode` (which also rewrites the object’s own config when placed), `print_sequence` (brim combining), filament maps on multi-nozzle printers with different nozzles, and layer sequences (only the extruder of a “Default” support brim); bed type doesn’t matter. The GUI builds the config as `PresetBundle::full_config()` with the plate’s filament maps, then applies the plate config (`BackgroundSlicingProcess.cpp`); footprint prints copy that on the UI thread. `Print::apply` also normalizes support layering by the plate’s prime tower, handled by `PlateInputs` (section 6.1). |
| V6 | jagua-rs: item model (single simple polygon?), whether its polygon simplification is conservative, bin-packing support, threading model. | M3 spike | Fall back to option C. | Open. |
| V7 | For each support generator (normal, tree, organic): every base extrusion lies within one island, roles distinguish base from interface, and a standalone base fill is feasible. | M4 start | Clip extrusions by polygon instead of the point test; limit merging to generators that qualify. | Resolved differently in M4: suppression lists exact extrusions, so no point test is needed. Normal and organic qualify; Tree Slim/Strong/Hybrid draw their own toolpaths and are excluded (section 6.7, As built). |
| V8 | In every label mode (M486, `EXCLUDE_OBJECT`, M624/M625, comments), code outside labels always prints. | M4 | Find another way to keep shared regions printing, or disable merging for that label mode. | Holds by construction (section 6.7, As built): shared support is emitted before any start label of the pass, and pending end labels are flushed by its first travel. Comment labels are tested; a printed test on each firmware is still due (section 10). |
| V9 | How upstream Orca treats an unknown print key when opening a fork 3MF: ignored, warning, or error. | M0 | Document the behavior; consider stripping the key when it’s at its default. | **Done.** Unknown keys are dropped silently on load, never an error; Orca lists them in an information dialog only when the 3MF’s version is newer than the app’s. A dropped key is lost if upstream saves the project again. Upstream already leaves newly added keys out of the G-code config block to keep output identical (`GCode.cpp`, `append_full_config`); doing the same for `support_merge_across_objects` at its default would make G6 identical apart from the version header. |
| V10 | Which object steps support generation depends on in Orca, and whether slicing, supports and brim can run without the remaining object steps. | M0 | If supports need perimeters, footprint prints run those too and cost more; revisit the concurrency default and background profiles. | **Done; doesn’t hold.** Supports need perimeters and prepare-infill, sometimes infill, and there’s no early-stop API (section 6.1). |
| V11 | Whether the layer loop and tool ordering can emit extrusions that belong to no object, and where. | M4 start | Revise the proposed position in the layer (section 6.7). | Resolved in M4: in the pass of the extruder printing the settings object's base, after first-layer brims, with a per-layer fallback (section 6.7, As built). |
| V12 | How Orca sizes the prime tower before slicing, and whether the real tower can exceed that size. | M0 | Keep a margin on the tower’s outline, sized from measurements. | **Done; the real tower can be larger.** The estimate (`PartPlate::estimate_wipe_tower_footprint`) uses the smallest object layer height and ignores layer height profiles and range modifiers; thinner layers, ramming rounding and Type 1 nozzle-change volumes can all make the real tower deeper. Nothing moves a tower that grew; the conflict checker reports it. Keep the margin, and use the real tower outline when the plate is already sliced. |

### 12.2 Risks

| Risk | Impact | Mitigation |
| --- | --- | --- |
| A position-dependent step that adds geometry is missed, or appears upstream later | Profiles wrong at some positions | V1 found none; A1′ test at bed edges and exclusion volumes (section 9); post-slice conflict check. |
| A footprint print’s config differs from the plate’s | Profiles silently wrong; conflicts after slicing | Build config through the plate’s code path (V5); include it in the cache key; conflict check and re-arrange action. |
| Composite items on jagua-rs are harder than expected | M3 slips | Keep backend A as default; fall back to option C (raster). |
| Support fill code can’t easily fill an arbitrary merged region | M4 slips | Refactor into a standalone fill function; limit v1 to base and raft layers. |
| A support extrusion spans more than one island | Suppression skips too much or too little | Debug assertion; clipping fallback (V7). |
| Footprint-print brim differs from the real brim | Rare conflicts | V3; the conflict check and re-arrange action catch the rest. |
| Footprint prints cost most of a slice (V10, confirmed) | Slower first arrange | Measure in M0; concurrency; background profiles. |
| Auto brim width reads process-wide tables written by the GUI | Data races between concurrent footprint prints | Run the brim step one at a time against a snapshot (section 6.1). |
| Backend B can’t reproduce Orca’s order-dependent plate rules | Different plate assignments from backend A | Keep backend A for multi-plate arranges until solved (section 12.3). |
| First arrange on a fresh plate is slow (minutes on large plates with tree or organic supports) | Poor first impression | Explicit arranges only; concurrent footprint prints; optional background profiles; profile cache; per-object progress; cancel; “Arrange without footprints”. |
| Z clearance default is wrong | Parts fuse, or tucking rarely happens | Configurable; validated by fixture 2’s physical print. |
| Rust in the build burdens contributors and packagers | Slower adoption | Build flag to leave it out; backend A works without it. |
| Maintaining a patched jagua-rs | Rebase work on jagua-rs updates | Pin the version; offer the extension upstream. |
| License compatibility | Distribution risk | Orca is AGPL-3.0, jagua-rs is MPL-2.0, sparrow is MIT. These are generally considered compatible, but get a proper review before shipping. |
| Cancel-object behavior differs by firmware | Unsupported overhangs after a cancel | Emit shared regions outside object labels; test each label mode (V8). |
| Very large plates (200+ parts) | Slow arrange | Band cap, shadow-first checks, effort levels, wall-clock cap. |
| Code reused from other pull requests is poor | Inherited defects and maintenance cost | Code-quality review before reuse (section 2.4); reimplement where it falls short. |

### 12.3 Open questions

- Should support merging default to on once it’s proven? It changes G-code, so off is safer for a first release.
- Should background profiles default to on once their idle CPU cost is measured?
- Should brims merge too? They cause the same conflicts and could reuse the merge pass in v2.
- Which objectives to expose: centered, corner-aligned, fewest plates, or shortest travel?
- Do any per-plate settings actually change geometry, and how often does arrange move parts between plates with different settings (V5)?
- Merged regions use one fill whatever generator produced them. Should the base-pattern requirement be dropped from the merge signature?
- How should backend B reproduce Orca’s plate rules, which are order-dependent penalties rather than groups? One option: backend B nests one plate at a time, and C++ picks the parts offered to each plate with the existing rules.
- Should arranging a selection, with unselected parts fixed, be added? It would let parts tuck under parts that stay put, but it’s new behavior for Orca users.
- Possibly worth reporting upstream (to confirm): supports read perimeters and the surface types set by prepare-infill, but changes to those steps don’t appear to invalidate supports (`PrintObject.cpp`).
- How long is acceptable for the best layout? The M3 benchmark measures packing quality against time, and the default effort level is set from that.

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

Checked against upstream commit `4d714aa04` (V4).

| Area | Location |
| --- | --- |
| Arrange core | `src/libslic3r/Arrange.{hpp,cpp}`, `ModelArrange.{hpp,cpp}` (per-item polygon: `get_instance_arrange_poly`), `IMEXArrange.{hpp,cpp}` |
| Arrange jobs (GUI) | `src/slic3r/GUI/Jobs/ArrangeJob.{hpp,cpp}`, `FillBedJob.{hpp,cpp}` |
| Nesting library | `deps_src/libnest2d/` (Orca-modified; NFP placer in `include/libnest2d/placers/nfpplacer.hpp`) |
| Print pipeline | `src/libslic3r/Print.{hpp,cpp}`, `PrintObject.cpp`, `PrintApply.cpp` |
| Layers | `src/libslic3r/Layer.{hpp,cpp}` |
| Supports | `src/libslic3r/Support/` (tree support, support parameters, and so on) |
| Brim | `src/libslic3r/Brim.cpp` |
| G-code | `src/libslic3r/GCode.cpp` |
| Conflict checking | `src/libslic3r/GCode/ConflictChecker.{hpp,cpp}` |
| Plates | `src/slic3r/GUI/PartPlate.{hpp,cpp}` |
| Background slicing | `src/slic3r/GUI/BackgroundSlicingProcess.{hpp,cpp}` |
| Item hulls | `ModelObject::convex_hull_2d`, `ModelInstance::get_arrange_polygon` in `src/libslic3r/Model.cpp` |
| Keep-out zones, tower estimate | `src/slic3r/GUI/PartPlate.cpp` (arrange preprocessing; wipe tower estimate) |
| Arrange settings UI | `src/slic3r/GUI/GLCanvas3D.cpp` (arrange settings popup; AppConfig section `arrange`) |
| Building a `Print` without a plate | `tests/fff_print/test_helpers.cpp` |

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
| 2.2 | 5 December 2026 | Results of V1–V4 and V10 against `4d714aa04`. Section 2.1 rewritten: support-type margins, no brim modeling, 45° rotations, order-dependent plate rules, more keep-out zones, selection ignored. A1′ restated as containment with clipping off; XY moves re-run tree and organic supports (2.3, 6.6). Footprint prints run perimeters and prepare-infill through a fork entry point, with clipping off and plate-level inputs passed in (6.1). Support brims are part of the support, so the merge step no longer moves before the brim step, and brim vs brim never collides (6.3, 6.7). Backend A integration points named (6.4). Plate rules, scope of an arrange and keep-out zones corrected (6.5). Belt printers and arranging a selection added to non-goals. Status column in 12.1. |
| 2.3 | 6 December 2026 | Related work (2.4): overlapping pull requests and branches, with a code-quality review before reusing any of them. M3 waits for a concave nester to reach Orca (6.4, 10). |
| 2.4 | 6 December 2026 | Backend B chosen by a packing benchmark at the start of M3, not by what Orca adopts; portfolio option E added (2.4, 6.4, 10, 12). |
