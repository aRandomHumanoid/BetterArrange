#pragma once

// Fill Bed by footprints (docs/fork/footprint-arrange-design.md, section 6.5): copies of one part,
// placed around the other parts on the plate.

#include "FootprintArrange.hpp"
#include "RasterNester.hpp"

namespace Slic3r::footprint {

struct FillRequest
{
    // The part to copy, with its footprint applied (apply_footprint()), where it stands now.
    arrangement::ArrangePolygon prototype;
    // Its other instances on the plate, which the fill may move like the prototype.
    arrangement::ArrangePolygons instances;
    // What stays where it is: other parts on the plate, and excluded areas.
    arrangement::ArrangePolygons fixed;
    Polygon                      bed;
    arrangement::ArrangeParams   params;
    FootprintOf                  footprint_of;
    const LayerAware            *layer_aware = nullptr;
    RasterOptions                options;
    size_t                       max_copies = 500;
};

// Places the prototype, its instances and as many copies as fit on the plate. Returns them all,
// the prototype and instances first, in the order given; copies have priority 0, and those that
// don't fit have bed_idx UNARRANGED. Items are grown by footprint_inflation().
arrangement::ArrangePolygons fill_bed(const FillRequest &request);

} // namespace Slic3r::footprint
