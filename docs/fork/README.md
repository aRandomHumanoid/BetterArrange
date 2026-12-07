# BetterArrange: arranging by what parts really print

BetterArrange is a fork of OrcaSlicer that arranges parts by what they actually print, rather than by their outline plus a safety margin. The design and the measurements are in [footprint-arrange-design.md](footprint-arrange-design.md).

## What changes

- **Footprints.** Before arranging, each part is sliced on its own, with the settings of the plate it is on, to see what it prints on the bed at every height: its body, support, raft and brim. That result is its footprint. Parts are then kept apart by their footprints, not by a margin guessed from the support type. Footprints are cached, so only new or changed parts are sliced again.
- **Parts under overhangs.** A short part may stand under another part's overhang when the overhang starts high enough above it.
- **Concave nesting.** Parts are placed by their real outlines, holes included. A part can sit in another part's gap, opening or hole.
- **Merged supports.** With "Merge overlapping supports between objects" on, the support bases of different parts may overlap. Where they do, the slicer prints them once, as one support. This works between different parts, not just copies: their support layers are aligned. Arrange then lets supported parts stand closer. Support interfaces and rafts are never merged.
- **Fill Bed** uses footprints too. It packs copies in repeating patterns, turned by quarter turns where rotations are allowed, then fills the gaps left. Copies' brims, and their support bases when supports merge, may overlap. On a test set of 20 parts it fits 13% more copies than before, and fills all 20 plates in 0.1 s rather than 46 s.

## Settings

In the arrange settings popup (the gear next to Arrange):

| Setting | Default | What it does |
| --- | --- | --- |
| Use sliced footprints (supports, brim, raft) | On | Arrange by footprints. Off arranges by hulls, as OrcaSlicer does. |
| Allow parts under overhangs | On | Lets short parts stand under overhangs. |
| Clearance under overhangs | 1 mm | The least height between a part's top and an overhang above it. It is never less than two layers. |
| Nest into concave parts | On | Arrange by real outlines. Off arranges by footprint hulls. |
| Nesting effort | Medium | Low, Medium or High: higher effort nests closer and takes longer. |
| Show footprints on the bed | Off | Draws each part's footprint in the Prepare view: support base in amber, everything else in blue. |
| Slice footprints in the background | Off | Slices new or changed parts' footprints on one core while the app is idle, so Arrange starts at once. |

In the print settings, under Support > Advanced:

| Setting | Default | What it does |
| --- | --- | --- |
| Merge overlapping supports between objects | Off | Prints overlapping support bases of different parts once. Parts merge when they use the same support filaments, style, base pattern, spacing and line width. With several filaments, parts that flush into support don't merge. Normal and organic tree supports merge; Tree Slim, Strong and Hybrid don't. While it is on, support layers follow the object layers ("Independent support layer height" is off), so that different parts' supports line up. |

## When something goes wrong

- **Arrange checks its own result.** Every layout is checked against the footprints before it is applied. If the check fails, arrange falls back to a simpler method, and finally to OrcaSlicer's hull arrange, with a warning.
- **Conflicts after slicing.** If slicing still finds two parts' paths in conflict, a notification offers "Re-arrange to fix". It moves just those two parts on their plate, a little further from everything each time it is used.
- **Where it doesn't apply.** Footprints aren't used when printing by object, or on belt printers. There, arrange works as in OrcaSlicer.

## Building

Build as OrcaSlicer. The engine benchmark is optional; configure with `-DBETTERARRANGE_BUILD_BENCHMARK=ON` and see [sandboxes/arrange_benchmark/README.md](../../sandboxes/arrange_benchmark/README.md).
