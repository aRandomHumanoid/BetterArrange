#pragma once

// Glue between footprint profiles and Orca's arrange (Arrange.hpp).

#include "Footprint.hpp"

#include "libslic3r/Arrange.hpp"

#include <cstddef>
#include <functional>
#include <vector>

namespace Slic3r::footprint {

// Replaces an arrange item's outline with the convex hull of everything its part prints, in the
// item's frame (Z rotation removed, relative to the instance offset). The profile must have been
// built at the item's current rotation.
void apply_footprint(arrangement::ArrangePolygon &item, const FootprintProfile &profile);

// How much arrange grows an item that has a footprint: half the spacing, or with automatic spacing
// the 1 mm Orca keeps around parts without support. The footprint already holds support and brim.
coord_t footprint_inflation(coord_t min_obj_distance);

// The profile behind an item's footprint_id, and the Z rotation it was built at.
struct FootprintLookup
{
    const FootprintProfile *profile  = nullptr;
    double                  rotation = 0.;
};
using FootprintOf = std::function<FootprintLookup(int footprint_id)>;

// Checks an arranged layout independently of the nester, with plain polygon intersection. Items are
// grown by their inflation with round joins, which stays inside the square-joined growth the nester
// uses, so a correct layout never fails. Returns the indices into `moved` of placed items that
// overlap another moved item, or a fixed item they may collide with, on the same bed. Items with a
// footprint are checked with their footprint's outline rather than its hull.
std::vector<size_t> layout_collisions(const arrangement::ArrangePolygons &moved, const arrangement::ArrangePolygons &fixed,
                                      const FootprintOf &footprint_of);

} // namespace Slic3r::footprint
