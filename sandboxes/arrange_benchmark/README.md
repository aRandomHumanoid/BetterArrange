# Arrange engine benchmark (M3)

Compares nesting engines on the same part outlines and scores every layout with one exact check.
See `docs/fork/footprint-arrange-design.md`, section 6.4, "Choosing the engine", for the results.

Build with `-DBETTERARRANGE_BUILD_BENCHMARK=ON`, then run

    arrange_benchmark <directory> [<scenario name filter>]

It writes `<scenario>.instance.txt` for every scenario, runs engines A (OrcaSlicer's libnest2d arrange
on convex hulls) and C (the raster nester of Bambu Studio #13037, `RasterCandidate.*`) in process,
and also scores any `<scenario>.<engine>.out.txt` it finds. The file formats are described at the top
of `arrange_benchmark.cpp`. The raster candidate reads three effort knobs from the environment:
`RASTER_CELLS`, `RASTER_ANGLE_STEP` and `RASTER_PREFER_FILL`.

Engine B, sparrow, is the Rust crate `src/sparrow_arrange` of Bambu Studio #12119 with
`crate-type = ["staticlib", "rlib"]` and `sparrow_bench.rs` added as `src/bin/sparrow_bench.rs`:

    cargo build --release --locked --bin sparrow_bench
    sparrow_bench <scenario>.instance.txt "<scenario>.B sparrow 2s per bed.out.txt" 2 0
