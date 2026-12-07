# Packing study

Fills a plate with copies of each of a set of test parts, as Fill Bed does, and reports how many fit, how densely and how fast. The study drove the lattice fill in `src/libslic3r/FootprintArrange/FootprintFill.cpp` (design doc, section 6.5, "Fill Bed as built").

## Building

The tool is built with the benchmarks:

```
cmake -B build -DBETTERARRANGE_BUILD_BENCHMARK=ON ...
cmake --build build --config Release --target packing_study
```

## Making the parts

```
python make_parts.py <parts directory> [--seed N] [--count N]
```

It writes `part_<id>.stl` and `parts.tsv` (id, kind, whether the part needs support, and its size in mm). The defaults, seed 2026 and 200 parts, give 100 parts that need support under the default settings (flat overhangs, spheres, low-angle undersides) and 100 that never do.

## Running

```
packing_study --parts <parts directory> --out <output directory> --ids 2,6,20 [--set key=value]... [--rotate] [--raster] [--obstacles] [--png] [--verify]
```

Settings start from the full default print config with a 256 mm bed, support on and merged, and no skirt. `--set` overrides any key.

| Flag | Effect |
| --- | --- |
| `--rotate` | Allows rotations, as the arrange setting does. |
| `--raster` | Fills by the raster nester alone, as Fill Bed did before the lattice fill, for comparison. |
| `--obstacles` | Puts what a plate often has in the way: a 35 mm prime tower near the back right corner and an 18 by 28 mm calibration area in the front left one. |
| `--png` | Draws each filled plate. |
| `--verify` | Slices each filled plate and checks it for G-code conflicts. |

`results.md` in the output directory has one row per part: its footprint's area, the copies placed, the share of the bed they cover, the time to build the profile and to fill, whether the layout passes `layout_collisions()`, and, with `--verify`, whether the sliced plate is free of conflicts. Set `FOOTPRINT_FILL_TRACE=1` to print the time each stage of the fill takes.

## Results

These are 20 parts picked at random from the default 200, filled without and with rotations. "Raster" is the fill before the study, and "Lattice" the one built from it.

| Part | Kind | Support | Raster | Raster, rotations | Lattice | Lattice, rotations |
| ---: | --- | --- | ---: | ---: | ---: | ---: |
| 2 | cylinder | no | 20 | 20 | 20 | 20 |
| 6 | right triangle | no | 6 | 13 | 8 | 13 |
| 20 | gear | no | 59 | 56 | 59 | 60 |
| 21 | letter F | yes | 24 | 29 | 24 | 30 |
| 26 | blob | no | 39 | 43 | 42 | 48 |
| 36 | pyramid | no | 246 | 242 | 253 | 253 |
| 37 | bowl | yes | 324 | 306 | 331 | 331 |
| 39 | sphere | yes | 9 | 9 | 9 | 9 |
| 58 | star | no | 30 | 33 | 33 | 39 |
| 76 | pyramid | no | 39 | 39 | 43 | 46 |
| 79 | table | yes | 192 | 192 | 215 | 216 |
| 81 | ledge | yes | 15 | 19 | 15 | 18 |
| 84 | frame | no | 156 | 156 | 156 | 156 |
| 137 | mushroom | yes | 16 | 16 | 16 | 16 |
| 151 | bowl | yes | 23 | 20 | 23 | 23 |
| 155 | pipe | yes | 232 | 232 | 248 | 248 |
| 162 | steps | no | 361 | 361 | 400 | 400 |
| 164 | arc | no | 161 | 271 | 333 | 338 |
| 165 | pipe | yes | 232 | 232 | 248 | 248 |
| 179 | pipe | yes | 45 | 48 | 48 | 51 |
| **Total** | | | **2229** | **2337** | **2524** | **2563** |
| **Fill time, all 20** | | | **46 s** | **179 s** | **0.1 s** | **0.3 s** |

Every layout passes `layout_collisions()`, and every plate slices without a G-code conflict. Building the 20 profiles takes 0.7 s in all four runs.

With `--obstacles`, the raster nester places 2221 copies in 51.6 s. The lattice fill places 2380 in 0.2 s, or 2421 in 0.4 s with rotations.

Tiny parts, a 1.5 mm square for one, fill to the 500 copies Fill Bed allows in 0.01 s, with or without obstacles.

Where the lattice fill still falls short:

- **Ledge (81), with rotations.** The raster nester fits 19 by mixing orientations irregularly; lattices of one or two orientations fit 18.
- **Cylinder (2).** 20 copies, where a hexagonal packing that breaks off at the bed's edges could fit 22. The fill packs lattices, and the greedy pass fills from scratch, so neither finds it. With obstacles, the raster nester fits 19 and the lattice fill 18.

Both cost the raster nester 3 to 15 s per part, so racing it against the lattices isn't worth one copy.
