#pragma once

// Backend B of footprint arrange (docs/fork/footprint-arrange-design.md, section 6.4): a raster
// nester on the parts' real outlines, holes included, with height slabs for parts that stand under
// overhangs and support merge classes for support bases that print once.

#include "FootprintArrange.hpp"

#include "libslic3r/Arrange.hpp"
#include "libslic3r/Polygon.hpp"

#include <cstddef>

namespace Slic3r::footprint {

struct RasterOptions
{
    size_t cells       = 960; // grid cells along the bed's longer side: finer is denser and slower
    size_t max_slabs   = 4;   // height slabs; fewer merge into coarser, conservative ones
    size_t max_classes = 3;   // support merge classes with grids of their own; the rest don't merge
};

// The options for an effort level, 0 (low) to 2 (high). Rotations multiply the rasters per part, so
// they get coarser grids (design doc, section 6.4).
RasterOptions raster_options(int effort, bool rotations);

// Places `items` like arrangement::arrange(): fills in their translation, rotation and bed_idx,
// with bed_idx UNARRANGED for items that fit no plate. The excludes are fixed obstacles on their
// bed_idx. Items with a footprint are placed by its real outlines: per band, as height slabs, when
// they have bands (apply_footprint() with LayerAware), else its shadow at every height. Other items
// are placed by their poly. Every outline is grown by its item's inflation and rasterized
// conservatively, so placed outlines never come closer than the two inflations, as
// layout_collisions() checks. Two items' soft outlines may overlap only if both have the same merge
// signature and support layers.
void raster_arrange(arrangement::ArrangePolygons &items, const arrangement::ArrangePolygons &excludes, const Polygon &bed,
                    const arrangement::ArrangeParams &params, const FootprintOf &footprint_of, const RasterOptions &options = {});

} // namespace Slic3r::footprint
